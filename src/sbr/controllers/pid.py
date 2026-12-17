"""Kaskad (iç içe) PID kontrolcü.

    dış döngü (konum/hız):  θ_ref = kp_x·(x_ref − x) + kv·(v_ref − ẋ) + ki_x·∫(x_ref − x)dt
    iç döngü (açı):         τ     = kp_θ·(θ − θ_ref) + kd_θ·θ̇ + ki_θ·∫(θ − θ_ref)dt

İşaret yorumu: robot ileri gitmek için önce öne eğilmelidir (θ_ref > 0); iç döngü
bunu tekerleri geri sürerek sağlar, ardından tekerler gövdenin altına doğru ileri
sürülür. Bu minimum faz olmayan davranış, PID'nin yalnızca kaskad yapıyla
çalışabilmesinin nedenidir.

Ayar yöntemi (docs/02_kontrol.md): iç döngü önce tek başına ayarlanır (hızlı,
iyi sönümlü açı dinamiği), dış döngü ~20–30 kat daha yavaş seçilir. Doğrusal
modelde kapalı çevrim kutupları:
    iç:  −44 ± 36j rad/s,   dış: ≈ −1.2 ± 1j ve integral kutbu
"""

from __future__ import annotations

import numpy as np

from ..params import RobotParams


class CascadedPID:
    name = "PID"

    def __init__(
        self,
        p: RobotParams | None = None,
        dt: float = 5e-3,
        kp_theta: float = 6.0,
        kd_theta: float = 0.4,
        ki_theta: float = 0.0,
        kp_x: float = 0.3,
        kv: float = 0.3,
        ki_x: float = 0.1,
        theta_ref_max: float = np.radians(12.0),
        integral_max: float = 0.5,
        tau_max: float | None = None,
    ):
        self.dt = dt
        self.kp_theta, self.kd_theta, self.ki_theta = kp_theta, kd_theta, ki_theta
        self.kp_x, self.kv, self.ki_x = kp_x, kv, ki_x
        self.theta_ref_max = theta_ref_max
        self.integral_max = integral_max
        self.tau_max = tau_max if tau_max is not None else (p.tau_max if p else np.inf)
        self.reset()

    def reset(self) -> None:
        self.int_x = 0.0
        self.int_theta = 0.0

    def compute(self, t: float, s_hat: np.ndarray, x_ref: float, v_ref: float) -> float:
        x, th, xd, thd = s_hat
        e_x = x_ref - x
        e_v = v_ref - xd

        # Dış döngü + anti-windup (integratör sınırlaması)
        self.int_x = float(np.clip(self.int_x + e_x * self.dt, -self.integral_max, self.integral_max))
        th_ref = self.kp_x * e_x + self.kv * e_v + self.ki_x * self.int_x
        th_ref = float(np.clip(th_ref, -self.theta_ref_max, self.theta_ref_max))

        # İç döngü (türev terimi doğrudan jiroskop ölçümünden: türev tekmesi yok)
        e_th = th - th_ref
        self.int_theta = float(
            np.clip(self.int_theta + e_th * self.dt, -self.integral_max, self.integral_max)
        )
        tau = self.kp_theta * e_th + self.kd_theta * thd + self.ki_theta * self.int_theta
        return float(np.clip(tau, -self.tau_max, self.tau_max))

    def equivalent_state_feedback(self) -> np.ndarray:
        """İntegral terimleri hariç eşdeğer durum geri beslemesi: τ = −K s."""
        k = self.kp_theta
        return -np.array([k * self.kp_x, k, k * self.kv, self.kd_theta])
