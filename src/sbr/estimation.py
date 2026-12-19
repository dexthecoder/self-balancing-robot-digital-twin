"""Durum kestirimi — İP3.

Ham sensör ölçümünden (sensors.SensorSuite) s_hat = [x, θ, ẋ, θ̇] üretir.

Ortak arayüz:
    reset()
    update(t, y, tau_prev) -> s_hat     (her kontrol periyodunda bir kez)
        y        : [gyro, a_x, a_z, enc]
        tau_prev : bir önceki periyotta komut edilen tork (model tabanlı tahmin için)

Kestirimciler
    ComplementaryFilter  Jiroskop (yüksek frekans) + ivmeölçer açısı (düşük frekans).
                         Modelsiz, çok ucuz; jiroskop sapmasını kestiremez.
    KalmanFilter         Doğrusal (ayrık) model + jiroskop sapması ek durumu.
    KalmanFilter(nonlinear=True) → EKF: tahmin adımında doğrusal olmayan model
                         (RK4) ve her adımda sayısal Jacobian.
    delay_comp > 0       Bilinen ölçüm gecikmesi için öngörücü: filtre gecikmeli
                         zaman ekseninde güncellenir, çıkış saklanan girişlerle
                         model üzerinden şimdiki zamana taşınır (Smith öngörücüsü
                         fikrinin kestirimciye uygulanması).
"""

from __future__ import annotations

from collections import deque

import numpy as np

from .dynamics import discretize, linearize, rk4_step, state_derivative
from .params import RobotParams
from .sensors import SensorSpec, accel_tilt, imu_specific_force


def _preprocess(y: np.ndarray) -> tuple[float, float, float]:
    gyro, a_x, a_z, enc = y
    return accel_tilt(a_x, a_z), float(gyro), float(enc)


class IdealEstimator:
    """Karşılaştırma için: kestirimci yok, gecikmeli + gürültülü durum doğrudan kullanılır."""

    name = "İdeal"


class ComplementaryFilter:
    name = "CF"

    def __init__(self, p: RobotParams, dt: float, tau_c: float = 0.5, v_cutoff_hz: float = 20.0):
        self.p, self.dt = p, dt
        self.a = tau_c / (tau_c + dt)
        wc = 2 * np.pi * v_cutoff_hz
        self.b = np.exp(-wc * dt)  # hız türev filtresi katsayısı
        self.reset()

    def reset(self) -> None:
        self.th = None
        self.x_prev = None
        self.v = 0.0

    def update(self, t: float, y: np.ndarray, tau_prev: float = 0.0) -> np.ndarray:
        th_acc, gyro, enc = _preprocess(y)
        if self.th is None:
            self.th = th_acc
        else:
            self.th = self.a * (self.th + gyro * self.dt) + (1.0 - self.a) * th_acc
        x = self.p.r * (enc + self.th)
        if self.x_prev is not None:
            self.v = self.b * self.v + (1.0 - self.b) * (x - self.x_prev) / self.dt
        self.x_prev = x
        return np.array([x, self.th, self.v, gyro])


class KalmanFilter:
    """Durum z = [x, θ, ẋ, θ̇, b_g].

    Ölçüm modeli (acc_model):
      "full"  m = [a_x, gyro, enc]. İvmeölçer, IMU noktasının doğrusal ivmesi
              dahil modellenir: a_x ≈ ẍ + h θ̈ − g θ, burada (ẍ, θ̈) modelden
              durum ve girişe doğrusal bağlıdır → m = H z + D τ.
              EKF'de bu ilişki doğrusal olmayan modelle hesaplanır.
      "tilt"  m = [θ_acc, gyro, enc]. Klasik yaklaşım: ivmeölçer açısı doğrudan
              θ ölçümü sayılır, hareket kaynaklı ivme gürültü kabul edilir.
    """

    def __init__(
        self,
        p: RobotParams,
        dt: float,
        spec: SensorSpec | None = None,
        nonlinear: bool = False,
        delay_comp: float = 0.0,
        acc_model: str = "full",
        q_acc: float = 0.3,  # modellenmemiş doğrusal ivme spektral yoğunluğu [m/s²]
        q_alpha: float = 1.0,  # modellenmemiş açısal ivme [rad/s²]
        q_bias: float = 1e-3,  # jiroskop sapması rastgele yürüyüşü [rad/s/√s]
        acc_tilt_std: float = 0.03,  # "tilt" modelinde ivmeölçer açısının etkin σ'sı [rad]
        acc_model_std: float = 0.15,  # "full" modelde a_x model uyumsuzluğu σ'sı [m/s²]
    ):
        self.p, self.dt = p, dt
        self.spec = spec or SensorSpec()
        self.nonlinear = nonlinear
        self.acc_model = acc_model
        self.d = int(round(delay_comp / dt))
        base = "EKF" if nonlinear else "KF"
        suffix = "" if acc_model == "full" else "-tilt"
        self.name = base + suffix + ("+GT" if self.d > 0 else "")  # GT: gecikme telafisi

        A, B = linearize(p)
        Ad, Bd = discretize(A, B, dt)
        self.F = np.eye(5)
        self.F[:4, :4] = Ad
        self.G = np.zeros(5)
        self.G[:4] = Bd[:, 0]
        h = self.spec.imu_height
        enc_std = self.spec.enc_resolution / np.sqrt(12.0)
        if acc_model == "full":
            row = np.zeros(5)
            row[:4] = A[2, :] + h * A[3, :]
            row[1] -= p.g
            self.H = np.vstack([row, [0, 0, 0, 1, 1], [1.0 / p.r, -1.0, 0, 0, 0]])
            self.D = np.array([B[2, 0] + h * B[3, 0], 0.0, 0.0])
            acc_std = np.hypot(self.spec.acc_noise, acc_model_std)
            self.R = np.diag([acc_std**2, self.spec.gyro_noise**2, enc_std**2])
        elif acc_model == "tilt":
            self.H = np.array(
                [[0, 1.0, 0, 0, 0], [0, 0, 0, 1, 1], [1.0 / p.r, -1.0, 0, 0, 0]]
            )
            self.D = np.zeros(3)
            self.R = np.diag([acc_tilt_std**2, self.spec.gyro_noise**2, enc_std**2])
        else:
            raise ValueError(acc_model)
        # Süreç gürültüsü: ivme bozucuları hıza dt ile, konuma dt²/2 ile girer
        Q = np.zeros((5, 5))
        for pos, vel, q in ((0, 2, q_acc), (1, 3, q_alpha)):
            Q[pos, pos] = q**2 * dt**3 / 3
            Q[pos, vel] = Q[vel, pos] = q**2 * dt**2 / 2
            Q[vel, vel] = q**2 * dt
        Q[4, 4] = q_bias**2 * dt
        self.Q = Q
        self.reset()

    # ------------------------------------------------------------------ #
    def reset(self) -> None:
        self.z = None
        self.P = np.diag([1e-4, 1e-2, 1e-2, 1e-1, 0.05**2])
        self.U: deque = deque(maxlen=self.d + 1)
        self.u_meas = 0.0  # ölçüm anında uygulanmakta olan tork

    # --- süreç modeli -------------------------------------------------- #
    def _f(self, z: np.ndarray, u: float) -> np.ndarray:
        if self.nonlinear:
            out = z.copy()
            out[:4] = rk4_step(z[:4], u, self.p, self.dt)
            return out
        return self.F @ z + self.G * u

    def _jacobian(self, z: np.ndarray, u: float) -> np.ndarray:
        if not self.nonlinear:
            return self.F
        J = np.eye(5)
        eps = 1e-6
        for i in range(4):
            dz = np.zeros(5)
            dz[i] = eps
            J[:4, i] = (self._f(z + dz, u)[:4] - self._f(z - dz, u)[:4]) / (2 * eps)
        return J

    # --- ölçüm modeli -------------------------------------------------- #
    def _measurement(self, y: np.ndarray) -> np.ndarray:
        gyro, a_x, a_z, enc = y
        first = a_x if self.acc_model == "full" else accel_tilt(a_x, a_z)
        return np.array([first, gyro, enc])

    def _h(self, z: np.ndarray, u: float) -> np.ndarray:
        if self.nonlinear and self.acc_model == "full":
            sd = state_derivative(z[:4], u, self.p)
            f_x, _ = imu_specific_force(z[:4], sd, 0.0, self.spec.imu_height, self.p.g)
            return np.array([f_x, z[3] + z[4], z[0] / self.p.r - z[1]])
        return self.H @ z + self.D * u

    def _h_jacobian(self, z: np.ndarray, u: float) -> np.ndarray:
        if not (self.nonlinear and self.acc_model == "full"):
            return self.H
        Hk = self.H.copy()
        eps = 1e-6
        for i in range(4):
            dz = np.zeros(5)
            dz[i] = eps
            Hk[0, i] = (self._h(z + dz, u)[0] - self._h(z - dz, u)[0]) / (2 * eps)
        return Hk

    # --- Kalman adımları ----------------------------------------------- #
    def _predict(self, u: float) -> None:
        Fk = self._jacobian(self.z, u)
        self.z = self._f(self.z, u)
        self.P = Fk @ self.P @ Fk.T + self.Q

    def _correct(self, m: np.ndarray, u: float) -> None:
        Hk = self._h_jacobian(self.z, u)
        innov = m - self._h(self.z, u)
        S = Hk @ self.P @ Hk.T + self.R
        K = np.linalg.solve(S, Hk @ self.P).T
        self.z = self.z + K @ innov
        I_KH = np.eye(5) - K @ Hk
        self.P = I_KH @ self.P @ I_KH.T + K @ self.R @ K.T  # Joseph formu (sayısal kararlılık)

    def update(self, t: float, y: np.ndarray, tau_prev: float = 0.0) -> np.ndarray:
        m = self._measurement(y)
        if self.z is None:  # ilk ölçümle başlat (statik kabul)
            gyro, a_x, a_z, enc = y
            th0 = accel_tilt(a_x, a_z)
            self.z = np.array([self.p.r * (enc + th0), th0, 0.0, gyro, 0.0])
            self._correct(m, 0.0)
            return self.z[:4].copy()

        self.U.append(float(tau_prev))
        full = len(self.U) == self.d + 1
        if full:
            # Filtre gecikmeli zamanda (j = k − d): τ_{j−1} ile bir adım ilerlet.
            # Ölçüm anındaki ivme de τ_{j−1} ile oluşmuştur.
            u_j = self.U[0]
            self._predict(u_j)
            future = list(self.U)[1:]
        else:
            # Başlangıç: ölçümler hâlâ t = 0 anını gösteriyor; filtre orada bekler
            u_j = 0.0
            future = list(self.U)
        self._correct(m, u_j)

        if self.d == 0:
            return self.z[:4].copy()
        # Öngörücü: saklanan girişlerle şimdiki zamana taşı (yalnızca ortalama)
        z = self.z.copy()
        for u in future:
            z = self._f(z, u)
        return z[:4].copy()

    @property
    def bias_estimate(self) -> float:
        return float(self.z[4]) if self.z is not None else 0.0
