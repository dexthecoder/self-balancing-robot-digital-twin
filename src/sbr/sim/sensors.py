"""İP2 — IMU (jiroskop, ivmeölçer) ve enkoder modelleri.

Kanal başına gecikme, gürültü, bias ve enkoder nicemlemesi; gecikme çözünürlüğü fizik adımıdır.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from ..model.dynamics import PSI, PSID, TH, THD, S, WIPModel

# Ham sinyal düzeni (geçmiş tamponunda)
GYRO_P, GYRO_Y, ACC_X, ACC_Z, ENC_R, ENC_L = range(6)
N_RAW = 6


@dataclass
class SensorConfig:
    imu_delay: float = 0.0            # [s]
    encoder_delay: float = 0.0        # [s]
    state_delay: float | None = None  # ideal durum geri beslemesinin gecikmesi; None → max(imu, enc)
    gyro_noise: float = 0.002         # [rad/s] std
    gyro_bias: float = 0.0            # [rad/s] başlangıç kayması (pitch)
    gyro_bias_walk: float = 0.0       # [rad/s/√s] bias rastgele yürüyüşü
    accel_noise: float = 0.05         # [m/s²] std
    encoder_cpr: int | None = None    # None → motor parametresindeki CPR, 0 → nicemleme yok
    imu_height: float = 0.05          # IMU'nun aksa göre yüksekliği [m]
    state_noise: np.ndarray | float = 0.0  # ideal durum kanalına eklenen gürültü std (8,) ya da skaler

    def effective_state_delay(self) -> float:
        if self.state_delay is not None:
            return self.state_delay
        return max(self.imu_delay, self.encoder_delay)


@dataclass
class Measurement:
    """Kontrolcüye verilen ölçüm paketi."""

    t: float
    gyro: np.ndarray       # [pitch, yaw] rad/s
    accel: np.ndarray      # [x, z] m/s²
    encoders: np.ndarray   # [R, L] rad (gövdeye göre)
    state: np.ndarray      # gecikmeli (+ gürültülü) gerçek durum — İP3 öncesi "ideal kestirici"
    extra: dict = field(default_factory=dict)


class SensorSuite:
    def __init__(self, config: SensorConfig, model: WIPModel, dt_phys: float,
                 n_steps: int, rng: np.random.Generator) -> None:
        self.cfg = config
        self.model = model
        self.dt = dt_phys
        self.rng = rng
        cpr = config.encoder_cpr if config.encoder_cpr is not None else model.params.motor.encoder_cpr
        self.enc_res = 2 * np.pi / cpr if cpr else 0.0
        self.raw = np.zeros((n_steps + 1, N_RAW))
        self.states = np.zeros((n_steps + 1, 8))
        self.k = -1
        self.bias = config.gyro_bias

    # ---------------------------------------------------------- kayıt
    def true_signals(self, x: np.ndarray, nud: np.ndarray, alpha: float) -> np.ndarray:
        """Gürültüsüz, gecikmesiz sensör sinyalleri."""
        p = self.model.params
        h = self.cfg.imu_height
        th, thd, psd = x[TH], x[THD], x[PSID]
        sth, cth = np.sin(th), np.cos(th)
        sdd, thdd = nud[0], nud[1]
        # IMU noktasının ivmesi (ileri e_h ve normal e_z bileşenleri)
        a_h = sdd + h * (cth * thdd - sth * thd**2) - h * sth * psd**2
        a_z = -h * (sth * thdd + cth * thd**2)
        f_h = a_h + p.g * np.sin(alpha) * np.cos(x[PSI])
        f_z = a_z + p.g * np.cos(alpha)
        out = np.empty(N_RAW)
        out[GYRO_P] = thd
        out[GYRO_Y] = psd * cth
        out[ACC_X] = cth * f_h - sth * f_z
        out[ACC_Z] = sth * f_h + cth * f_z
        phi_R = (x[S] + 0.5 * p.d * x[PSI]) / p.r
        phi_L = (x[S] - 0.5 * p.d * x[PSI]) / p.r
        out[ENC_R] = phi_R - th
        out[ENC_L] = phi_L - th
        return out

    def record(self, x: np.ndarray, nud: np.ndarray, alpha: float) -> None:
        self.k += 1
        self.raw[self.k] = self.true_signals(x, nud, alpha)
        self.states[self.k] = x
        if self.cfg.gyro_bias_walk > 0.0:
            self.bias += self.cfg.gyro_bias_walk * np.sqrt(self.dt) * self.rng.standard_normal()

    def _delayed(self, buf: np.ndarray, delay: float) -> np.ndarray:
        j = max(0, self.k - int(round(delay / self.dt)))
        return buf[j]

    # ---------------------------------------------------------- örnekleme
    def sample(self, t: float) -> Measurement:
        c, rng = self.cfg, self.rng
        imu = self._delayed(self.raw, c.imu_delay)
        enc = self._delayed(self.raw, c.encoder_delay)
        gyro = imu[[GYRO_P, GYRO_Y]] + c.gyro_noise * rng.standard_normal(2)
        gyro[0] += self.bias
        accel = imu[[ACC_X, ACC_Z]] + c.accel_noise * rng.standard_normal(2)
        encoders = enc[[ENC_R, ENC_L]].copy()
        if self.enc_res > 0.0:
            encoders = np.floor(encoders / self.enc_res) * self.enc_res
        state = self._delayed(self.states, c.effective_state_delay()).copy()
        noise = np.broadcast_to(np.asarray(c.state_noise, dtype=float), (8,))
        if np.any(noise > 0):
            state += noise * rng.standard_normal(8)
        return Measurement(t, gyro, accel, encoders, state)
