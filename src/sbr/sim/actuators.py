"""İP2 — DC motor sürücüsü: istenen tork akım (i_max) ve gerilim (V_bat, zıt-EMK) sınırlarıyla kırpılır."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from ..model.params import MotorParams


@dataclass
class ActuatorConfig:
    model: str = "dc"               # "dc" (tork–hız eğrisi) | "ideal" (yalnız tork sınırı)
    delay: float = 0.0              # komut → uygulama ölü zamanı [s]
    torque_limit: float | None = None  # "ideal" model için [N·m]; None → motorun τ_max'ı


class MotorDrive:
    """İki motor (sağ, sol) için vektörel sürücü modeli."""

    def __init__(self, motor: MotorParams, config: ActuatorConfig | None = None) -> None:
        self.m = motor
        self.cfg = config or ActuatorConfig()

    def apply(self, cmd: np.ndarray, w_rel: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Tork komutu ve bağıl teker hızından (uygulanan tork, gerilim, akım)."""
        m = self.m
        kt = m.n * m.k_t * m.eta  # teker milinde N·m/A
        if self.cfg.model == "ideal":
            lim = self.cfg.torque_limit if self.cfg.torque_limit is not None else m.torque_max
            tau = np.clip(cmd, -lim, lim)
            i = tau / kt
            V = m.R * i + m.k_e * m.n * w_rel
            return tau, V, i
        back_emf = m.k_e * m.n * w_rel
        i = np.clip(np.asarray(cmd, dtype=float) / kt, -m.i_max, m.i_max)
        V = np.clip(m.R * i + back_emf, -m.V_bat, m.V_bat)
        i = np.clip((V - back_emf) / m.R, -m.i_max, m.i_max)
        V = m.R * i + back_emf
        return kt * i, V, i

    def available_torque(self, w_rel: float) -> tuple[float, float]:
        """Verilen hızda üretilebilecek (en küçük, en büyük) tork [N·m]."""
        lo, _, _ = self.apply(np.array([-1e6]), np.array([w_rel]))
        hi, _, _ = self.apply(np.array([1e6]), np.array([w_rel]))
        return float(lo[0]), float(hi[0])
