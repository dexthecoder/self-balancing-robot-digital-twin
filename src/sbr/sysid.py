"""Çevrim içi sistem tanılama (Recursive Least Squares) — İP5.

Hareket denklemleri (İP1) bilinmeyen parametrelere göre DOĞRUSALDIR:

  (x)  a11·ẍ + Ml·(cos θ θ̈ − sin θ θ̇²) + b_m·ω/r + b_r·ẋ + c_r·sgn(ẋ) + d_x = τ/r
  (θ)  Ml·(cos θ ẍ − g sin θ) + a22·θ̈ − b_m·ω = −τ                ω = ẋ/r − θ̇

  ϑ = [a11, Ml, a22, b_m, b_r, c_r, d_x]
  a11 = M + m_w + J_w/r²,  a22 = M l² + J_b,  d_x = (M+m_w) g sin α − F_dış (sabit bozucu)

İvmeleri gürültülü sayısal türevle hesaplamamak için her iki tarafa aynı
2. derece alçak geçiren filtre (state-variable filter, F(s) = ω_f²/(s+ω_f)²)
uygulanır; filtre doğrusal olduğundan ϑ sabitken F(y) = F(φ)ᵀϑ ilişkisi korunur
(cos θ ile çarpımlı terimler için küçük açı yaklaşımı dışında). Filtrelenmiş
ivmeler filtrenin iç durumundan türev alınmadan elde edilir.

RLS ayrıntıları
  * unutma faktörü λ (değişen parametreleri izlemek için)
  * kovaryans üst sınırı (zayıf uyarımda "covariance wind-up"ı önler)
  * parametre izdüşümü (fiziksel aralıklar)
  * ölü bölge: tork doygunluğu veya büyük açıda güncelleme yapılmaz
    (komut edilen tork uygulanan torka eşit değildir → yanlı kestirim)
"""

from __future__ import annotations

from dataclasses import replace

import numpy as np
from scipy.linalg import expm

from .params import RobotParams

PARAM_NAMES = ("a11", "Ml", "a22", "b_m", "b_r", "c_r", "d_x")
_V_EPS = 0.02


def params_to_theta(p: RobotParams, d_x: float = 0.0) -> np.ndarray:
    return np.array(
        [p.M + p.m_w + p.J_w / p.r**2, p.M * p.l, p.M * p.l**2 + p.J_b, p.b_m, p.b_r, p.c_r, d_x]
    )


def theta_to_params(theta: np.ndarray, base: RobotParams) -> RobotParams:
    """Kestirimden fiziksel parametrelere (teker kütlesi/ataleti/yarıçapı bilinen kabul edilir)."""
    a11, Ml, a22, b_m, b_r, c_r, _ = theta
    M = max(a11 - base.m_w - base.J_w / base.r**2, 0.05)
    l = max(Ml / M, 0.01)
    J_b = max(a22 - M * l**2, 1e-4)
    return replace(base, M=M, l=l, J_b=J_b, b_m=max(b_m, 0.0), b_r=max(b_r, 0.0), c_r=max(c_r, 0.0))


class StateVariableFilter:
    """Çok kanallı F(s) = ω²/(s+ω)²; her kanal için filtrelenmiş değer ve türevi."""

    def __init__(self, n_channels: int, cutoff_hz: float, dt: float):
        w = 2 * np.pi * cutoff_hz
        A = np.array([[0.0, 1.0], [-(w**2), -2 * w]])
        Bc = np.array([[0.0], [w**2]])
        Z = np.zeros((3, 3))
        Z[:2, :2] = A
        Z[:2, 2:] = Bc
        Phi = expm(Z * dt)
        self.Ad, self.Bd = Phi[:2, :2], Phi[:2, 2]
        self.n = n_channels
        self.reset()

    def reset(self, u0: np.ndarray | None = None) -> None:
        self.X = np.zeros((2, self.n))
        if u0 is not None:
            self.X[0] = u0

    def step(self, u: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        self.X = self.Ad @ self.X + np.outer(self.Bd, u)
        return self.X[0], self.X[1]


class RLSEstimator:
    def __init__(
        self,
        p_nominal: RobotParams,
        dt: float,
        forgetting: float = 0.995,
        cutoff_hz: float = 4.0,
        rel_uncertainty: float = 10.0,  # zayıf ön bilgi: kapalı çevrimde yakınsama için gerekli
        trace_max_factor: float = 4.0,
        theta_max: float = 0.4,
        outlier_sigma: float = 4.0,
        residual_floor: float = 0.003,  # [N·m]
        holdoff: float = 0.5,  # aykırı değerden sonra bekleme [s]
        quality_rms: float = 0.02,  # bu artık RMS'nin [N·m] üstünde kestirim "güvenilmez"
    ):
        self.p0 = p_nominal
        self.dt = dt
        self.lam = forgetting
        self.theta_max = theta_max
        self.outlier_sigma = outlier_sigma
        self.residual_floor = residual_floor
        self.holdoff = holdoff
        self.quality_rms = quality_rms
        self.theta0 = params_to_theta(p_nominal)
        sd = np.maximum(np.abs(self.theta0) * rel_uncertainty, [0, 0, 0, 1e-3, 0.02, 0.3, 1.0])
        self.P0 = np.diag(sd**2)
        self.trace_max = trace_max_factor * np.trace(self.P0)
        self.lo = np.array([0.3, 0.01, 2e-3, 0.0, 0.0, 0.0, -5.0])
        self.hi = np.array([6.0, 2.0, 0.5, 0.05, 2.0, 2.0, 5.0])
        self.svf = StateVariableFilter(8, cutoff_hz, dt)
        self.reset()

    def reset(self) -> None:
        self.theta = self.theta0.copy()
        self.P = self.P0.copy()
        self.svf.reset()
        self.n_updates = 0
        self.n_rejected = 0
        self.k = 0
        self.last_residual = np.zeros(2)
        self.res_ms = np.full(2, self.residual_floor**2)  # artıkların kayan ortalama karesi
        self.holdoff_until = 0
        self.accept_until = 0
        self.event_pending = False
        self.change_times: list[float] = []  # kalıcı değişim algılanan anlar [s]
        self.buffer: list = []

    def update(self, s: np.ndarray, tau_prev: float) -> bool:
        """Bir ölçüm adımı; güncelleme yapıldıysa True döner."""
        p = self.p0
        _, th, xd, thd = s
        w = xd / p.r - thd
        u = np.array(
            [xd, thd, w, np.tanh(xd / _V_EPS), np.sin(th) * thd**2, np.sin(th), tau_prev, np.cos(th)]
        )
        if self.k == 0:
            self.svf.reset(u)
        F, dF = self.svf.step(u)
        self.k += 1
        if self.k < int(0.2 / self.dt):  # filtre geçici rejimi
            return False

        xdd, thdd = dF[0], dF[1]
        c = F[7]
        # Denklem (x) r ile ölçeklenir → iki denklem de N·m biriminde
        phi1 = p.r * np.array([xdd, c * thdd - F[4], 0.0, F[2] / p.r, F[0], F[3], 1.0])
        y1 = F[6]
        phi2 = np.array([0.0, c * xdd - p.g * F[5], thdd, -F[2], 0.0, 0.0, 0.0])
        y2 = -F[6]

        # Ölü bölge: doygunluk/büyük açı → komut ≠ uygulanan tork veya model dışı bölge
        w_abs = abs(w)
        avail = p.tau_max * max(0.0, 1 - w_abs / p.omega_max) if tau_prev * w > 0 else p.tau_max
        if abs(tau_prev) > 0.9 * avail or abs(th) > self.theta_max:
            return False

        # Olay algılama: öngörü hatası birden büyürse ya geçici bir dış etki
        # (itme → reddet) ya da kalıcı bir parametre değişimi (yük → öğren) vardır.
        # Ayırt edici özellik kalıcılıktır: bekleme süresi sonunda hata hâlâ
        # büyükse değişim kalıcı kabul edilir ve kovaryans sıfırlanır.
        pred_err = np.array([y1 - phi1 @ self.theta, y2 - phi2 @ self.theta])
        thr = self.outlier_sigma * np.sqrt(np.maximum(self.res_ms, self.residual_floor**2))
        outlier = self.n_updates > 100 and bool(np.any(np.abs(pred_err) > thr))
        if self.k < self.holdoff_until:
            self.buffer.append((phi1, y1, phi2, y2))  # karar verilene kadar sakla
            return False
        if self.event_pending:
            self.event_pending = False
            if outlier:
                # Kalıcı değişim → kovaryansı sıfırla, bekleme süresindeki veriyi
                # de kullanarak hızlıca yeniden öğren
                self.P = self.P0.copy()
                self.res_ms = np.maximum(self.res_ms, pred_err**2)
                self.accept_until = self.k + int(1.0 / self.dt)
                self.change_times.append(self.k * self.dt)
                for item in self.buffer:
                    self._rls_step(*item)
                outlier = False
            self.buffer.clear()  # geçici olaysa tampon atılır
        if outlier and self.k >= self.accept_until:
            self.n_rejected += 1
            self.event_pending = True
            self.holdoff_until = self.k + int(self.holdoff / self.dt)
            self.buffer = [(phi1, y1, phi2, y2)]
            return False
        self.res_ms = 0.99 * self.res_ms + 0.01 * pred_err**2
        self._rls_step(phi1, y1, phi2, y2)
        self.last_residual = np.array([y1 - phi1 @ self.theta, y2 - phi2 @ self.theta])
        return True

    def _rls_step(self, phi1, y1, phi2, y2) -> None:
        for phi, y, lam in ((phi1, y1, self.lam), (phi2, y2, 1.0)):
            Pphi = self.P @ phi
            denom = lam + phi @ Pphi
            K = Pphi / denom
            self.theta = self.theta + K * (y - phi @ self.theta)
            self.P = (self.P - np.outer(K, Pphi)) / lam
        self.P = 0.5 * (self.P + self.P.T)
        tr = np.trace(self.P)
        if tr > self.trace_max:
            self.P *= self.trace_max / tr
        self.theta = np.clip(self.theta, self.lo, self.hi)
        self.n_updates += 1

    def params(self) -> RobotParams:
        return theta_to_params(self.theta, self.p0)

    @property
    def residual_rms(self) -> float:
        """Modelin veriyi ne kadar açıkladığı (iki denklemin artık RMS'si) [N·m]."""
        return float(np.sqrt(np.max(self.res_ms)))

    @property
    def trustworthy(self) -> bool:
        return self.residual_rms < self.quality_rms

    @property
    def disturbance_force(self) -> float:
        return float(self.theta[6])
