"""İP1 — Doğrusal olmayan WIP modeli (derivation.py'nin NumPy karşılığı).

Durum x = [s, θ, ψ, ṡ, θ̇, ψ̇, X, Y], girdi u = [τ_R, τ_L]; θ zemin normalinden ölçülür.
M(θ) ν̇ = h(q, ν) + Q(τ, sürtünme, bozucu).
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Callable, Union

import numpy as np

from .params import GROUNDS, GroundParams, RobotParams

# Durum indeksleri
S, TH, PSI, SD, THD, PSID, X, Y = range(8)
N_STATES = 8
STATE_NAMES = ("s", "theta", "psi", "s_dot", "theta_dot", "psi_dot", "X", "Y")

SlopeSpec = Union[float, Callable[[float], float]]


@dataclass(frozen=True)
class Disturbance:
    """Dış bozucu etkiler (bir anlık değerleri)."""

    push_force: float = 0.0    # ileri yönde gövdeye yatay itme [N]
    push_height: float = 0.15  # itmenin aksa göre uygulama yüksekliği [m]
    pitch_torque: float = 0.0  # gövdeye doğrudan yunuslama torku [N·m]
    yaw_torque: float = 0.0    # gövdeye sapma torku [N·m]


NO_DISTURBANCE = Disturbance()


@dataclass
class ContactInfo:
    """Temas teşhisi: modelin 'kaymadan yuvarlanma' varsayımı geçerli mi?"""

    normal_force: float     # toplam zemin normal kuvveti [N]
    traction_force: float   # gereken toplam teğetsel zemin kuvveti [N]
    friction_ratio: float   # |F_t| / (μ N)  (>1 → kayma)
    slipping: bool
    lift_off: bool


class WIPModel:
    """Doğrusal olmayan iki tekerli ters sarkaç modeli.

    slope: sabit eğim [rad] ya da α(X); coulomb: yuvarlanma direncinin tanh kısmı.
    """

    def __init__(
        self,
        params: RobotParams,
        ground: GroundParams = GROUNDS["beton"],
        slope: SlopeSpec = 0.0,
        coulomb: bool = True,
    ) -> None:
        self.params = params
        self.ground = ground
        self.slope = slope
        self.coulomb = coulomb

    # ------------------------------------------------------------------ yardımcı
    def alpha(self, x: np.ndarray) -> float:
        return float(self.slope(x[X])) if callable(self.slope) else float(self.slope)

    def mass_matrix(self, theta: float) -> np.ndarray:
        p = self.params
        K = p.m_b * p.l**2 + p.I_bx - p.I_bz
        Jw = p.I_wa + p.J_r
        M = np.zeros((3, 3))
        M[0, 0] = p.M_total + 2.0 * Jw / p.r**2
        M[0, 1] = M[1, 0] = p.m_b * p.l * np.cos(theta) - 2.0 * p.J_r / p.r
        M[1, 1] = p.I_by + p.m_b * p.l**2 + 2.0 * p.J_r
        M[2, 2] = (
            p.I_bz
            + K * np.sin(theta) ** 2
            + 2.0 * p.I_wd
            + (p.m_w + Jw / p.r**2) * p.d**2 / 2.0
        )
        return M

    def bias(self, x: np.ndarray, alpha: float | None = None) -> np.ndarray:
        """Yerçekimi + merkezcil/Coriolis terimleri h(q, ν) (sağ tarafta)."""
        p = self.params
        a = self.alpha(x) if alpha is None else alpha
        th, ps = x[TH], x[PSI]
        sd, thd, psd = x[SD], x[THD], x[PSID]
        sth, cth = np.sin(th), np.cos(th)
        K = p.m_b * p.l**2 + p.I_bx - p.I_bz
        mgl = p.m_b * p.g * p.l
        h_s = p.m_b * p.l * sth * (thd**2 + psd**2) - p.M_total * p.g * np.sin(a) * np.cos(ps)
        h_th = mgl * (np.cos(a) * sth - np.sin(a) * cth * np.cos(ps)) + K * sth * cth * psd**2
        h_psi = (
            -2.0 * K * sth * cth * thd * psd
            - p.m_b * p.l * sth * sd * psd
            + mgl * np.sin(a) * sth * np.sin(ps)
        )
        return np.array([h_s, h_th, h_psi])

    def wheel_rates(self, x: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """(φ̇_R, φ̇_L) teker mutlak açısal hızları ve (ω_rel) gövdeye göre hızlar."""
        p = self.params
        v = np.array([x[SD] + 0.5 * p.d * x[PSID], x[SD] - 0.5 * p.d * x[PSID]])
        phid = v / p.r
        return phid, phid - x[THD]

    def generalized_forces(
        self,
        x: np.ndarray,
        tau: np.ndarray,
        dist: Disturbance = NO_DISTURBANCE,
        alpha: float | None = None,
    ) -> np.ndarray:
        """Motor torkları, sürtünme ve bozucuların genelleştirilmiş kuvvetleri."""
        p, gnd = self.params, self.ground
        a = self.alpha(x) if alpha is None else alpha
        phid, w_rel = self.wheel_rates(x)
        # Motor/dişli viskoz sürtünmesi gövde–teker arasında etkir
        tau_eff = np.asarray(tau, dtype=float) - p.motor.b_m * w_rel
        # Zemin: yuvarlanma direnci (Coulomb) + viskoz sönüm, temas noktasında
        v = phid * p.r
        F = gnd.b_g * phid / p.r
        if self.coulomb and gnd.c_rr > 0.0:
            N_wheel = 0.5 * p.M_total * p.g * np.cos(a)
            F = F + gnd.c_rr * N_wheel * np.tanh(v / gnd.v_eps)
        th = x[TH]
        Q_s = tau_eff.sum() / p.r - F.sum() + dist.push_force
        Q_th = -tau_eff.sum() + dist.push_force * dist.push_height * np.cos(th) + dist.pitch_torque
        Q_psi = (
            0.5 * p.d / p.r * (tau_eff[0] - tau_eff[1])
            - 0.5 * p.d * (F[0] - F[1])
            + dist.yaw_torque
        )
        return np.array([Q_s, Q_th, Q_psi])

    # ------------------------------------------------------------- dinamik
    def accelerations(
        self,
        x: np.ndarray,
        tau: np.ndarray,
        dist: Disturbance = NO_DISTURBANCE,
    ) -> np.ndarray:
        """ν̇ = (s̈, θ̈, ψ̈)."""
        a = self.alpha(x)
        M = self.mass_matrix(x[TH])
        rhs = self.bias(x, a) + self.generalized_forces(x, tau, dist, a)
        # s–θ bloğu 2×2 (analitik çözüm), ψ ayrık
        det = M[0, 0] * M[1, 1] - M[0, 1] ** 2
        sdd = (M[1, 1] * rhs[0] - M[0, 1] * rhs[1]) / det
        thdd = (M[0, 0] * rhs[1] - M[0, 1] * rhs[0]) / det
        psidd = rhs[2] / M[2, 2]
        return np.array([sdd, thdd, psidd])

    def derivative(
        self,
        x: np.ndarray,
        tau: np.ndarray,
        dist: Disturbance = NO_DISTURBANCE,
    ) -> np.ndarray:
        """ẋ = f(x, u, d) — 8 durumlu tam model."""
        nud = self.accelerations(x, tau, dist)
        xd = np.empty(N_STATES)
        xd[S], xd[TH], xd[PSI] = x[SD], x[THD], x[PSID]
        xd[SD], xd[THD], xd[PSID] = nud
        xd[X] = x[SD] * np.cos(x[PSI])
        xd[Y] = x[SD] * np.sin(x[PSI])
        return xd

    # ---------------------------------------------------------- enerji
    def kinetic_energy(self, x: np.ndarray) -> float:
        nu = x[[SD, THD, PSID]]
        return float(0.5 * nu @ self.mass_matrix(x[TH]) @ nu)

    def potential_energy(self, x: np.ndarray) -> float:
        """Sabit eğim için potansiyel enerji (referans: X=0, aks yüksekliği)."""
        p = self.params
        a = self.alpha(x)
        return float(
            p.g * np.sin(a) * (p.M_total * x[X] + p.m_b * p.l * np.sin(x[TH]) * np.cos(x[PSI]))
            + p.g * np.cos(a) * p.m_b * p.l * np.cos(x[TH])
        )

    def total_energy(self, x: np.ndarray) -> float:
        return self.kinetic_energy(x) + self.potential_energy(x)

    # -------------------------------------------------------- teşhis
    def contact(
        self,
        x: np.ndarray,
        nud: np.ndarray,
        dist: Disturbance = NO_DISTURBANCE,
    ) -> ContactInfo:
        """Zemin normal/teğetsel kuvveti; kayma (|F_t| > μN) ve kalkma kontrolü."""
        p = self.params
        a = self.alpha(x)
        th, thd, psd = x[TH], x[THD], x[PSID]
        sdd, thdd = nud[0], nud[1]
        a_n = -p.l * (np.sin(th) * thdd + np.cos(th) * thd**2)
        N = p.M_total * p.g * np.cos(a) + p.m_b * a_n
        F_t = (
            p.M_total * sdd
            + p.m_b * p.l * (np.cos(th) * thdd - np.sin(th) * (thd**2 + psd**2))
            + p.M_total * p.g * np.sin(a) * np.cos(x[PSI])
            - dist.push_force
        )
        lift = N <= 0.0
        ratio = np.inf if lift else abs(F_t) / (self.ground.mu * N)
        return ContactInfo(float(N), float(F_t), float(ratio), bool(ratio > 1.0), bool(lift))


def upright_state(theta0: float = 0.0, **kw: float) -> np.ndarray:
    """Kolaylık: başlangıç durumu oluşturur, ör. upright_state(0.1, s_dot=0.2)."""
    x = np.zeros(N_STATES)
    x[TH] = theta0
    for k, v in kw.items():
        x[STATE_NAMES.index(k)] = v
    return x
