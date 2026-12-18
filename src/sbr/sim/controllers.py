"""İP2 — Kontrolcü arayüzü ve ortamı sınamak için temel kontrolcüler (asıl tasarım İP4'te)."""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass

import numpy as np
from scipy.linalg import solve_discrete_are

from ..model.linearize import linearize, to6
from ..model.params import RobotParams
from .sensors import Measurement


@dataclass(frozen=True)
class Reference:
    """Hareket referansı (t anında)."""

    s: float = 0.0          # yol [m]
    v: float = 0.0          # ileri hız [m/s]
    psi: float = 0.0        # sapma açısı [rad]
    psi_rate: float = 0.0   # sapma hızı [rad/s]


class Controller(ABC):
    name: str = "controller"

    def reset(self, dt: float) -> None:
        """Simülasyon başında çağrılır; dt kontrol periyodudur."""
        self.dt = dt

    @abstractmethod
    def compute(self, t: float, meas: Measurement, ref: Reference) -> np.ndarray:
        """[τ_R, τ_L] tork komutu döndürür [N·m]."""


class ZeroController(Controller):
    """Açık çevrim: motorlara tork verilmez (kararsızlığı göstermek için)."""

    name = "acik_cevrim"

    def compute(self, t: float, meas: Measurement, ref: Reference) -> np.ndarray:
        return np.zeros(2)


class BaselineLQR(Controller):
    """Nominal düz-zemin modelinden ayrık LQR + konum integrali (LQI); Q, R Bryson kuralıyla."""

    name = "baseline_lqr"

    def __init__(
        self,
        params: RobotParams,
        max_dev: tuple[float, ...] = (0.25, 0.06, 0.3, 0.5, 0.8, 1.5),
        max_int: float | None = 0.25,
        max_torque: float = 0.4,
        int_limit: float = 1.0,
    ) -> None:
        self.params = params
        dev = list(max_dev) + ([max_int] if max_int else [])
        self.Q = np.diag(1.0 / np.asarray(dev) ** 2)
        self.R = np.eye(2) / max_torque**2
        self.integral = max_int is not None and max_int > 0
        self.int_limit = int_limit
        self.K: np.ndarray | None = None

    def reset(self, dt: float) -> None:
        super().reset(dt)
        ssd = linearize(self.params).discretize(dt)
        A, B = ssd.A, ssd.B
        if self.integral:
            A = np.block([[A, np.zeros((6, 1))], [dt * np.eye(1, 6), np.eye(1)]])
            B = np.vstack([B, np.zeros((1, 2))])
        P = solve_discrete_are(A, B, self.Q, self.R)
        self.K = np.linalg.solve(self.R + B.T @ P @ B, B.T @ P @ A)
        self.closed_loop_poles = np.linalg.eigvals(A - B @ self.K)
        self.z = 0.0

    def compute(self, t: float, meas: Measurement, ref: Reference) -> np.ndarray:
        x = to6(meas.state)
        x_ref = np.array([ref.s, 0.0, ref.psi, ref.v, 0.0, ref.psi_rate])
        e = x - x_ref
        e[2] = (e[2] + np.pi) % (2 * np.pi) - np.pi
        if self.integral:
            u = -self.K @ np.append(e, self.z)
            self.z = float(np.clip(self.z + self.dt * e[0], -self.int_limit, self.int_limit))
            return u
        return -self.K @ e
