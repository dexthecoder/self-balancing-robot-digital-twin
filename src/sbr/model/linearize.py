"""İP1 — Denge noktası, doğrusallaştırma ve durum-uzay modeli.

6 durum [s, θ, ψ, ṡ, θ̇, ψ̇], girdi [τ_R, τ_L]. Düz zeminde ileri–yunuslama ve
sapma alt sistemleri ayrışır.
"""

from __future__ import annotations

from dataclasses import dataclass, replace

import numpy as np
from scipy.signal import cont2discrete

from .dynamics import N_STATES, PSI, PSID, SD, TH, THD, Disturbance, WIPModel
from .params import GroundParams, RobotParams

STATE6 = ("s", "theta", "psi", "s_dot", "theta_dot", "psi_dot")
INPUTS = ("tau_R", "tau_L")
_IDX6 = np.array([0, TH, PSI, SD, THD, PSID])  # 8'li durumdan 6'lıya


def to6(x8: np.ndarray) -> np.ndarray:
    return np.asarray(x8)[_IDX6]


def to8(x6: np.ndarray) -> np.ndarray:
    x = np.zeros(N_STATES)
    x[_IDX6] = x6
    return x


# ----------------------------------------------------------------- denge
def slope_limits(params: RobotParams, ground: GroundParams | None = None) -> dict[str, float]:
    """Statik dengenin mümkün olduğu en dik eğimler [rad]: geometrik, tork, çekiş."""
    p = params
    out = {
        "geometrik": float(np.arcsin(min(1.0, p.m_b * p.l / (p.M_total * p.r)))),
        "tork": float(np.arcsin(min(1.0, 2 * p.motor.torque_max / (p.M_total * p.g * p.r)))),
    }
    if ground is not None:
        out["cekis"] = float(np.arctan(ground.mu))
    out["etkin"] = min(out.values())
    return out


def max_static_slope(params: RobotParams, ground: GroundParams | None = None) -> float:
    """`slope_limits` içindeki en kısıtlayıcı sınır [rad]."""
    return slope_limits(params, ground)["etkin"]


def equilibrium(params: RobotParams, alpha: float = 0.0) -> tuple[np.ndarray, np.ndarray]:
    """Eğim α'da yokuş yukarı bakan, duran robotun denge noktası (x_eq, u_eq).

    τ_Σ* = M g r sinα,  θ* = α + arcsin(M r sinα / (m_b l)).
    """
    p = params
    ratio = p.M_total * p.r * np.sin(alpha) / (p.m_b * p.l)
    if abs(ratio) > 1.0:
        raise ValueError(
            f"α={np.degrees(alpha):.1f}° eğiminde statik denge yok "
            f"(geometrik sınır ±{np.degrees(slope_limits(p)['geometrik']):.1f}°)."
        )
    x_eq = np.zeros(N_STATES)
    x_eq[TH] = alpha + np.arcsin(ratio)
    tau_sum = p.M_total * p.g * p.r * np.sin(alpha)
    return x_eq, np.array([0.5 * tau_sum, 0.5 * tau_sum])


# ---------------------------------------------------------- durum uzayı
@dataclass
class StateSpace:
    A: np.ndarray
    B: np.ndarray
    C: np.ndarray
    D: np.ndarray
    E: np.ndarray | None = None          # bozucu girdi matrisi (itme kuvveti)
    x_eq: np.ndarray | None = None        # 6'lı denge durumu
    u_eq: np.ndarray | None = None
    state_names: tuple[str, ...] = STATE6
    input_names: tuple[str, ...] = INPUTS
    output_names: tuple[str, ...] = ()
    dt: float | None = None               # None → sürekli zaman

    @property
    def poles(self) -> np.ndarray:
        return np.linalg.eigvals(self.A)

    def controllability_matrix(self) -> np.ndarray:
        n = self.A.shape[0]
        blocks = [self.B]
        for _ in range(n - 1):
            blocks.append(self.A @ blocks[-1])
        return np.hstack(blocks)

    def observability_matrix(self) -> np.ndarray:
        n = self.A.shape[0]
        blocks = [self.C]
        for _ in range(n - 1):
            blocks.append(blocks[-1] @ self.A)
        return np.vstack(blocks)

    def is_controllable(self, tol: float = 1e-9) -> bool:
        Wc = self.controllability_matrix()
        return np.linalg.matrix_rank(Wc, tol=tol * np.linalg.norm(Wc)) == self.A.shape[0]

    def is_observable(self, tol: float = 1e-9) -> bool:
        Wo = self.observability_matrix()
        return np.linalg.matrix_rank(Wo, tol=tol * np.linalg.norm(Wo)) == self.A.shape[0]

    def discretize(self, dt: float, method: str = "zoh") -> "StateSpace":
        """Sürekli modeli örnekleme süresi dt ile ayrıklaştırır (varsayılan ZOH)."""
        if self.dt is not None:
            raise ValueError("Model zaten ayrık.")
        Ad, Bd, Cd, Dd, _ = cont2discrete((self.A, self.B, self.C, self.D), dt, method=method)
        Ed = None
        if self.E is not None:
            Ed = cont2discrete((self.A, self.E, self.C, np.zeros((self.C.shape[0], self.E.shape[1]))),
                               dt, method=method)[1]
        return replace(self, A=Ad, B=Bd, C=Cd, D=Dd, E=Ed, dt=dt)

    def subsystem(self, states: tuple[str, ...], inputs_T: np.ndarray,
                  input_names: tuple[str, ...]) -> "StateSpace":
        """Durumların alt kümesi ve girdi dönüşümü u = T v ile alt sistem."""
        idx = [self.state_names.index(s) for s in states]
        A = self.A[np.ix_(idx, idx)]
        B = self.B[idx] @ inputs_T
        C = np.eye(len(idx))
        return StateSpace(
            A, B, C, np.zeros((len(idx), B.shape[1])),
            E=None if self.E is None else self.E[idx],
            x_eq=None if self.x_eq is None else self.x_eq[idx],
            state_names=states, input_names=input_names,
            output_names=states, dt=self.dt,
        )

    def pitch_subsystem(self) -> "StateSpace":
        """İleri–yunuslama alt sistemi, girdi τ_Σ (her teker τ_Σ/2)."""
        T = np.array([[0.5], [0.5]])
        return self.subsystem(("s", "theta", "s_dot", "theta_dot"), T, ("tau_sum",))

    def yaw_subsystem(self) -> "StateSpace":
        """Sapma alt sistemi, girdi τ_Δ (τ_R = +τ_Δ/2, τ_L = −τ_Δ/2)."""
        T = np.array([[0.5], [-0.5]])
        return self.subsystem(("psi", "psi_dot"), T, ("tau_diff",))


def sensor_output_matrix(params: RobotParams) -> tuple[np.ndarray, tuple[str, ...]]:
    """Enkoder (φ_i − θ) ve jiroskop (θ̇, ψ̇) için doğrusal çıkış matrisi C."""
    r, d = params.r, params.d
    C = np.zeros((4, 6))
    C[0, :3] = [1 / r, -1.0, d / (2 * r)]
    C[1, :3] = [1 / r, -1.0, -d / (2 * r)]
    C[2, 4] = 1.0
    C[3, 5] = 1.0
    return C, ("enc_R", "enc_L", "gyro_pitch", "gyro_yaw")


def _linear_model(params: RobotParams, ground: GroundParams | None) -> WIPModel:
    # Coulomb direnci v=0'da türevlenemez; doğrusal modele yalnız viskoz terimler girer
    g = ground if ground is not None else GroundParams(c_rr=0.0)
    return WIPModel(params, g, coulomb=False)


def linearize(
    params: RobotParams,
    alpha: float = 0.0,
    ground: GroundParams | None = None,
    eps: float = 1e-6,
) -> StateSpace:
    """Denge noktası etrafında sayısal (merkezi fark) doğrusallaştırma."""
    model = _linear_model(params, ground)
    model.slope = alpha
    x_eq8, u_eq = equilibrium(params, alpha)
    x_eq = to6(x_eq8)

    def f(x6: np.ndarray, u: np.ndarray, F: float = 0.0) -> np.ndarray:
        x8 = to8(x6)
        return to6(model.derivative(x8, u, Disturbance(push_force=F)))

    n, m = 6, 2
    A = np.zeros((n, n))
    B = np.zeros((n, m))
    for i in range(n):
        dx = np.zeros(n)
        dx[i] = eps
        A[:, i] = (f(x_eq + dx, u_eq) - f(x_eq - dx, u_eq)) / (2 * eps)
    for j in range(m):
        du = np.zeros(m)
        du[j] = eps
        B[:, j] = (f(x_eq, u_eq + du) - f(x_eq, u_eq - du)) / (2 * eps)
    E = ((f(x_eq, u_eq, eps) - f(x_eq, u_eq, -eps)) / (2 * eps)).reshape(n, 1)
    C, out_names = sensor_output_matrix(params)
    return StateSpace(A, B, C, np.zeros((C.shape[0], m)), E=E, x_eq=x_eq, u_eq=u_eq,
                      output_names=out_names)


def linearize_analytic(params: RobotParams, b_m: float | None = None,
                       b_g: float = 0.0) -> StateSpace:
    """Düz zeminde dik denge için kapalı-form doğrusal model (küçük açı)."""
    p = params
    bm = p.motor.b_m if b_m is None else b_m
    Jw = p.I_wa + p.J_r
    M11 = p.M_total + 2 * Jw / p.r**2
    M12 = p.m_b * p.l - 2 * p.J_r / p.r
    M22 = p.I_by + p.m_b * p.l**2 + 2 * p.J_r
    M33 = p.I_bz + 2 * p.I_wd + (p.m_w + Jw / p.r**2) * p.d**2 / 2
    Mpl = np.array([[M11, M12], [M12, M22]])
    Mi = np.linalg.inv(Mpl)

    # Sürtünme: τ_eff = τ − b_m(φ̇ − θ̇), F = b_g φ̇ / r
    Dpl = np.array([
        [-2 * bm / p.r**2 - 2 * b_g / p.r**2, 2 * bm / p.r],
        [2 * bm / p.r, -2 * bm],
    ])
    Gpl = np.array([0.0, p.m_b * p.g * p.l])  # θ katsayısı
    Bpl = np.array([[1 / p.r, 1 / p.r], [-1.0, -1.0]])

    A = np.zeros((6, 6))
    B = np.zeros((6, 2))
    A[0, 3] = A[1, 4] = A[2, 5] = 1.0
    # [s̈, θ̈] = Mi (G θ + D [ṡ, θ̇] + B u)
    A[3:5, 1] = Mi @ Gpl
    A[3:5, 3:5] = Mi @ Dpl
    B[3:5] = Mi @ Bpl
    # ψ̈ = [d/(2r)(τ_R − τ_L) − (d/2)² (2 b_m/r² + 2 b_g/r²) ψ̇] / M33
    c = p.d / (2 * p.r)
    A[5, 5] = -(c**2) * 2 * (bm + b_g) / M33
    B[5] = np.array([c, -c]) / M33
    C, out_names = sensor_output_matrix(p)
    E = np.zeros((6, 1))
    E[3:5, 0] = Mi @ np.array([1.0, 0.15])  # itme, varsayılan yükseklik 0.15 m
    return StateSpace(A, B, C, np.zeros((4, 2)), E=E, x_eq=np.zeros(6),
                      u_eq=np.zeros(2), output_names=out_names)


def open_loop_report(params: RobotParams, alpha: float = 0.0) -> str:
    """Açık çevrim kararlılık/kontrol edilebilirlik özet metni."""
    ss = linearize(params, alpha)
    poles = np.sort_complex(ss.poles)
    unstable = poles[poles.real > 1e-9]
    lines = [
        f"Eğim α = {np.degrees(alpha):.2f}°,  θ* = {np.degrees(ss.x_eq[1]):.3f}°,"
        f"  τ* = {ss.u_eq.round(4).tolist()} N·m",
        "Kutuplar: " + ", ".join(f"{p.real:+.3f}{p.imag:+.3f}j" for p in poles),
        f"Kararsız kutup sayısı: {len(unstable)}"
        + (f"  (en hızlı: {unstable.real.max():.2f} 1/s → "
           f"zaman sabiti {1e3 / unstable.real.max():.0f} ms)" if len(unstable) else ""),
        f"Kontrol edilebilir: {ss.is_controllable()},  Gözlenebilir (enkoder+jiroskop): "
        f"{ss.is_observable()}",
    ]
    return "\n".join(lines)
