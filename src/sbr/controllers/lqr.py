"""Ayrık zamanlı LQR (ve integral eylemli LQI) kontrolcü.

Model: dik denge noktasında doğrusallaştırılmış, ZOH ile ayrıklaştırılmış
    s[k+1] = Ad s[k] + Bd τ[k]
Maliyet: J = Σ (eᵀ Q e + τᵀ R τ),  e = s − s_ref
Ağırlıklar Bryson kuralıyla seçilir: Q_ii = 1 / (izin verilen maks. sapma_i)².

Takip için ileri besleme: s_ref = [x_ref, θ_ss(v_ref), v_ref, 0] ve
τ = τ_ss(v_ref) − K (s − s_ref), burada (θ_ss, τ_ss) sabit hız trim değerleridir.

LQI: konum hatasının integrali ek durum olarak eklenir; eğim ya da Coulomb
sürtünmesi gibi sabit bozucularda kalıcı konum hatasını giderir.
"""

from __future__ import annotations

import numpy as np
from scipy.linalg import solve_discrete_are

from ..dynamics import discretize, linearize, steady_velocity_trim
from ..params import RobotParams

# Bryson kuralı için izin verilen maksimum sapmalar
DEFAULT_MAX_DEV = {
    "x": 0.10,  # m
    "theta": 0.05,  # rad (~3°)
    "x_dot": 0.5,  # m/s
    "theta_dot": 1.0,  # rad/s
    "int_x": 0.05,  # m·s (yalnızca LQI)
    "tau": 0.30,  # N·m
}


def dlqr(Ad: np.ndarray, Bd: np.ndarray, Q: np.ndarray, R: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Ayrık Riccati denkleminin çözümü; K ve P döndürür (u = −K x)."""
    P = solve_discrete_are(Ad, Bd, Q, R)
    K = np.linalg.solve(R + Bd.T @ P @ Bd, Bd.T @ P @ Ad)
    return K, P


class LQRController:
    def __init__(
        self,
        p: RobotParams | None = None,
        dt: float = 5e-3,
        Q: np.ndarray | None = None,
        R: np.ndarray | None = None,
        integral: bool = False,
        feedforward: bool = True,
        integral_max: float = 0.5,
        max_dev: dict | None = None,
    ):
        self.p = p or RobotParams()
        self.dt = dt
        self.integral = integral
        self.feedforward = feedforward
        self.integral_max = integral_max
        self.name = "LQI" if integral else "LQR"

        dev = {**DEFAULT_MAX_DEV, **(max_dev or {})}
        A, B = linearize(self.p)
        Ad, Bd = discretize(A, B, dt)
        names = ["x", "theta", "x_dot", "theta_dot"]
        if integral:
            # z = [s, ∫(x − x_ref)dt],  z_i[k+1] = z_i[k] + dt·x[k]
            Ad = np.block([[Ad, np.zeros((4, 1))], [np.array([[dt, 0, 0, 0]]), np.eye(1)]])
            Bd = np.vstack([Bd, [[0.0]]])
            names.append("int_x")
        if Q is None:
            Q = np.diag([1.0 / dev[n] ** 2 for n in names])
        if R is None:
            R = np.array([[1.0 / dev["tau"] ** 2]])
        self.Q, self.R = Q, R
        self.Ad, self.Bd = Ad, Bd
        self.K, self.P = dlqr(Ad, Bd, Q, R)
        self.reset()

    def reset(self) -> None:
        self.int_x = 0.0

    def closed_loop_poles(self) -> np.ndarray:
        """Sürekli zamana çevrilmiş kapalı çevrim kutupları [rad/s]."""
        z = np.linalg.eigvals(self.Ad - self.Bd @ self.K).astype(complex)
        return np.log(z) / self.dt

    def compute(self, t: float, s_hat: np.ndarray, x_ref: float, v_ref: float) -> float:
        if self.feedforward:
            th_ss, tau_ss = steady_velocity_trim(self.p, v_ref)
        else:
            th_ss, tau_ss = 0.0, 0.0
        e = np.asarray(s_hat, dtype=float) - np.array([x_ref, th_ss, v_ref, 0.0])
        if self.integral:
            self.int_x = float(np.clip(self.int_x + e[0] * self.dt, -self.integral_max, self.integral_max))
            e = np.append(e, self.int_x)
        tau = tau_ss - float((self.K @ e)[0])
        return float(np.clip(tau, -self.p.tau_max, self.p.tau_max))
