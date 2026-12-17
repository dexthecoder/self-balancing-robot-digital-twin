"""İki tekerli ters sarkaç (Wheeled Inverted Pendulum) dinamik modeli — İP1.

Düzlemsel (pitch + ileri hareket) model, Lagrange yöntemiyle türetilmiştir.
Ayrıntılı türetme: docs/01_dinamik_model.md

Genelleştirilmiş koordinatlar  q = [x, θ]
    x : teker ekseninin zemin boyunca konumu [m]   (x = r·φ, kaymasız yuvarlanma)
    θ : gövdenin düşeyden sapma açısı [rad]         (θ > 0: gövde +x yönüne eğik)

Durum vektörü   s = [x, θ, ẋ, θ̇]
Giriş           τ : motorların tekerlere uyguladığı toplam tork [N m]
                    (tepki torku −τ gövdeye etki eder)
Bozucular       F_d : gövde KM'sine etki eden yatay kuvvet [N] (itme)
                α   : zemin eğimi [rad] (α > 0: +x yönünde yokuş yukarı)

Hareket denklemleri  M(q) q̈ = h(q, q̇, τ, F_d, α):

    [ a11            M l cos(θ+α) ] [ẍ]   [ Q_x + M l sin(θ+α) θ̇² − (M+m_w) g sin α ]
    [ M l cos(θ+α)   a22          ] [θ̈] = [ Q_θ + M g l sin θ                       ]

    a11 = M + m_w + J_w / r²,   a22 = M l² + J_b
    Q_x = τ/r − b_m (ẋ/r − θ̇)/r − b_r ẋ − c_r sgn(ẋ) + F_d cos α
    Q_θ = −τ + b_m (ẋ/r − θ̇) + F_d l cos θ
"""

from __future__ import annotations

import numpy as np

from .params import RobotParams

STATE_NAMES = ("x", "theta", "x_dot", "theta_dot")
N_STATES = 4

# Coulomb sürtünmesindeki sgn(ẋ) yerine kullanılan yumuşak tanh genişliği [m/s].
# Sayısal integrasyonda süreksizlikten kaçınmak içindir.
_V_EPS = 5e-3


def relative_wheel_speed(s: np.ndarray, p: RobotParams) -> float:
    """Motor milinin gövdeye göre açısal hızı ω_rel = ẋ/r − θ̇ [rad/s]."""
    return s[2] / p.r - s[3]


def state_derivative(
    s: np.ndarray,
    tau: float,
    p: RobotParams,
    F_d: float = 0.0,
    alpha: float = 0.0,
) -> np.ndarray:
    """Doğrusal olmayan model: ṡ = f(s, τ, F_d, α)."""
    _, th, xd, thd = s
    c = np.cos(th + alpha)
    sn = np.sin(th + alpha)

    a11 = p.M + p.m_w + p.J_w / p.r**2
    a12 = p.M * p.l * c
    a22 = p.M * p.l**2 + p.J_b

    w_rel = xd / p.r - thd
    Q_x = (
        tau / p.r
        - p.b_m * w_rel / p.r
        - p.b_r * xd
        - p.c_r * np.tanh(xd / _V_EPS)
        + F_d * np.cos(alpha)
    )
    Q_th = -tau + p.b_m * w_rel + F_d * p.l * np.cos(th)

    h1 = Q_x + p.M * p.l * sn * thd**2 - (p.M + p.m_w) * p.g * np.sin(alpha)
    h2 = Q_th + p.M * p.g * p.l * np.sin(th)

    det = a11 * a22 - a12**2  # > 0: M(q) her zaman pozitif tanımlı
    xdd = (a22 * h1 - a12 * h2) / det
    thdd = (-a12 * h1 + a11 * h2) / det
    return np.array([xd, thd, xdd, thdd])


def mechanical_energy(s: np.ndarray, p: RobotParams, alpha: float = 0.0) -> float:
    """Toplam mekanik enerji T + V [J] (model doğrulama testleri için)."""
    x, th, xd, thd = s
    T = 0.5 * (p.M + p.m_w + p.J_w / p.r**2) * xd**2
    T += p.M * p.l * np.cos(th + alpha) * xd * thd
    T += 0.5 * (p.M * p.l**2 + p.J_b) * thd**2
    V = (p.M + p.m_w) * p.g * x * np.sin(alpha) + p.M * p.g * p.l * np.cos(th)
    return float(T + V)


def rk4_step(s, tau, p, dt, F_d=0.0, alpha=0.0) -> np.ndarray:
    """Girişler adım boyunca sabit tutularak klasik 4. derece Runge-Kutta adımı."""
    k1 = state_derivative(s, tau, p, F_d, alpha)
    k2 = state_derivative(s + 0.5 * dt * k1, tau, p, F_d, alpha)
    k3 = state_derivative(s + 0.5 * dt * k2, tau, p, F_d, alpha)
    k4 = state_derivative(s + dt * k3, tau, p, F_d, alpha)
    return s + (dt / 6.0) * (k1 + 2 * k2 + 2 * k3 + k4)


# ---------------------------------------------------------------------- #
# Doğrusallaştırma
# ---------------------------------------------------------------------- #
def linearize(p: RobotParams) -> tuple[np.ndarray, np.ndarray]:
    """Dik denge noktası (s = 0, τ = 0, α = 0) etrafında analitik doğrusallaştırma.

    ṡ ≈ A s + B τ.  Coulomb sürtünmesi (c_r) türevlenemediğinden ihmal edilir.
    """
    a11 = p.M + p.m_w + p.J_w / p.r**2
    a12 = p.M * p.l
    a22 = p.M * p.l**2 + p.J_b
    M0 = np.array([[a11, a12], [a12, a22]])
    M0_inv = np.linalg.inv(M0)

    # q̈ = M0⁻¹ (G q + D q̇ + E τ)
    G = np.array([[0.0, 0.0], [0.0, p.M * p.g * p.l]])
    D = np.array(
        [
            [-p.b_m / p.r**2 - p.b_r, p.b_m / p.r],
            [p.b_m / p.r, -p.b_m],
        ]
    )
    E = np.array([1.0 / p.r, -1.0])

    A = np.zeros((4, 4))
    A[0:2, 2:4] = np.eye(2)
    A[2:4, 0:2] = M0_inv @ G
    A[2:4, 2:4] = M0_inv @ D
    B = np.zeros((4, 1))
    B[2:4, 0] = M0_inv @ E
    return A, B


def numerical_linearization(
    p: RobotParams,
    s0: np.ndarray | None = None,
    tau0: float = 0.0,
    alpha: float = 0.0,
    eps: float = 1e-6,
) -> tuple[np.ndarray, np.ndarray]:
    """Merkezi farklarla sayısal Jacobian (analitik sonucu doğrulamak için)."""
    s0 = np.zeros(4) if s0 is None else np.asarray(s0, dtype=float)
    A = np.zeros((4, 4))
    for i in range(4):
        d = np.zeros(4)
        d[i] = eps
        A[:, i] = (
            state_derivative(s0 + d, tau0, p, alpha=alpha)
            - state_derivative(s0 - d, tau0, p, alpha=alpha)
        ) / (2 * eps)
    B = (
        state_derivative(s0, tau0 + eps, p, alpha=alpha)
        - state_derivative(s0, tau0 - eps, p, alpha=alpha)
    ).reshape(4, 1) / (2 * eps)
    return A, B


def discretize(A: np.ndarray, B: np.ndarray, dt: float) -> tuple[np.ndarray, np.ndarray]:
    """Sıfırıncı derece tutucu (ZOH) ile ayrıklaştırma: s[k+1] = Ad s[k] + Bd τ[k]."""
    from scipy.linalg import expm

    n, m = A.shape[0], B.shape[1]
    Z = np.zeros((n + m, n + m))
    Z[:n, :n] = A
    Z[:n, n:] = B
    Phi = expm(Z * dt)
    return Phi[:n, :n], Phi[:n, n:]


# ---------------------------------------------------------------------- #
# Denge analizi
# ---------------------------------------------------------------------- #
def slope_equilibrium(p: RobotParams, alpha: float) -> tuple[float, float]:
    """α eğimli zeminde hareketsiz denge için gereken (θ_eq, τ_eq).

    ẍ = θ̈ = 0, ẋ = θ̇ = 0 ⇒
        τ_eq = (M + m_w) g r sin α
        sin θ_eq = τ_eq / (M g l)
    Gereken tork τ_max'ı aşıyorsa ya da |sin θ_eq| > 1 ise robot bu eğimde
    duramaz (ValueError).
    """
    tau_eq = (p.M + p.m_w) * p.g * p.r * np.sin(alpha)
    ratio = tau_eq / (p.M * p.g * p.l)
    if abs(ratio) > 1.0 or abs(tau_eq) > p.tau_max:
        raise ValueError(f"α = {np.degrees(alpha):.1f}° eğiminde statik denge yok")
    return float(np.arcsin(ratio)), float(tau_eq)


def max_holdable_slope(p: RobotParams) -> float:
    """Tork sınırı ile tutulabilecek en büyük eğim [rad]."""
    s = p.tau_max / ((p.M + p.m_w) * p.g * p.r)
    return float(np.arcsin(min(s, 1.0)))


def steady_velocity_trim(p: RobotParams, v: float) -> tuple[float, float]:
    """Düz zeminde sabit v hızında gidiş için (θ_ss, τ_ss) (viskoz sürtünmeli).

    τ_ss = (b_m / r + b_r r) v,   sin θ_ss = b_r r v / (M g l)
    """
    tau_ss = (p.b_m / p.r + p.b_r * p.r) * v
    th_ss = np.arcsin(np.clip(p.b_r * p.r * v / (p.M * p.g * p.l), -1, 1))
    return float(th_ss), float(tau_ss)
