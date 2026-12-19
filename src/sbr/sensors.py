"""Sensör modelleri — İP3.

Gövdeye bağlı 6 eksenli IMU (yalnızca pitch düzlemi kullanılır) ve motor
millerindeki artımlı enkoderler modellenir.

Ölçüm vektörü  y = [gyro, a_x, a_z, enc]
    gyro : pitch açısal hızı + sabit sapma (bias) + beyaz gürültü [rad/s]
    a_x, a_z : gövde ekseninde özgül kuvvet (ivmeölçer) + gürültü [m/s²]
               Yalnızca yerçekimini değil, IMU noktasının doğrusal ivmesini de
               içerir → ivmeölçerden hesaplanan açı hareket sırasında bozulur.
    enc  : motorun gövdeye göre açısı φ − θ, enkoder çözünürlüğüne kuantize [rad]

Gecikme simülatör tarafından uygulanır (Scenario.sensor_delay).
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .params import RobotParams


@dataclass(frozen=True)
class SensorSpec:
    gyro_noise: float = 0.01  # σ [rad/s]  (≈ 0.6 °/s, MPU-6050 sınıfı)
    gyro_bias: float = 0.02  # sabit sapma [rad/s] (kalibre edilmemiş, ≈ 1.1 °/s)
    acc_noise: float = 0.05  # σ [m/s²] her eksen
    imu_height: float = 0.10  # IMU'nun teker ekseninden yüksekliği [m]
    enc_cpr: int = 1320  # teker turu başına sayım (11 PPR × 30 redüksiyon × 4)

    @property
    def enc_resolution(self) -> float:
        return 2.0 * np.pi / self.enc_cpr


def imu_specific_force(s: np.ndarray, sdot: np.ndarray, alpha: float, h: float, g: float):
    """IMU noktasındaki özgül kuvvetin gövde eksenindeki bileşenleri (f_x, f_z)."""
    _, th, _, thd = s
    xdd, thdd = sdot[2], sdot[3]
    # Dünya çerçevesinde IMU ivmesi: teker merkezi (eğim boyunca) + gövde dönmesi
    ax = xdd * np.cos(alpha) + h * (thdd * np.cos(th) - thd**2 * np.sin(th))
    az = xdd * np.sin(alpha) - h * (thdd * np.sin(th) + thd**2 * np.cos(th))
    fx_w, fz_w = ax, az + g  # özgül kuvvet = ivme − yerçekimi vektörü
    # Gövde çerçevesi: e_x = (cos θ, −sin θ), e_z = (sin θ, cos θ)
    f_x = fx_w * np.cos(th) - fz_w * np.sin(th)
    f_z = fx_w * np.sin(th) + fz_w * np.cos(th)
    return f_x, f_z


def accel_tilt(a_x: float, a_z: float) -> float:
    """İvmeölçerden eğim açısı: statik durumda θ_acc = θ."""
    return float(np.arctan2(-a_x, a_z))


class SensorSuite:
    def __init__(self, spec: SensorSpec | None = None):
        self.spec = spec or SensorSpec()

    def measure(
        self,
        s: np.ndarray,
        sdot: np.ndarray,
        alpha: float,
        p: RobotParams,
        rng: np.random.Generator,
    ) -> np.ndarray:
        sp = self.spec
        gyro = s[3] + sp.gyro_bias + sp.gyro_noise * rng.standard_normal()
        f_x, f_z = imu_specific_force(s, sdot, alpha, sp.imu_height, p.g)
        a_x = f_x + sp.acc_noise * rng.standard_normal()
        a_z = f_z + sp.acc_noise * rng.standard_normal()
        rel = s[0] / p.r - s[1]
        res = sp.enc_resolution
        enc = np.floor(rel / res) * res
        return np.array([gyro, a_x, a_z, enc])
