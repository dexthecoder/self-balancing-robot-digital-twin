"""Dolaylı (indirect) adaptif LQR — İP5.

"Kesinlik eşdeğerliği" (certainty equivalence) yaklaşımı:
  1. RLS (sysid.py) her kontrol adımında fiziksel parametreleri kestirir.
  2. Her ``update_period`` saniyede kestirilen modelle doğrusallaştırma ve
     ayrık Riccati çözümü tekrarlanır → yeni LQI kazancı.
  3. Kestirilen Coulomb sürtünmesi ve sabit bozucu kuvvet (ör. eğim) için
     ileri besleme torku ve buna karşılık gelen denge açısı eklenir.

Güvenlik önlemleri: olay tetiklemeli adaptasyon (yalnızca kalıcı bir değişim
algılandıktan sonra), artık kalitesi ve fiziksel makullük kapıları,
kestirim yeterli sayıda güncellemeden sonra kullanılır,
kazanç değişimi bir adımda en fazla ``max_gain_change`` oranında olabilir,
Riccati çözümü başarısızsa eski kazanç korunur.
"""

from __future__ import annotations

import numpy as np

from ..dynamics import discretize, linearize
from ..params import RobotParams
from ..sysid import PARAM_NAMES, RLSEstimator
from .lqr import DEFAULT_MAX_DEV, dlqr

_V_EPS = 0.02


class AdaptiveLQR:
    name = "Adaptif"

    def __init__(
        self,
        p: RobotParams | None = None,
        dt: float = 5e-3,
        update_period: float = 0.2,
        min_updates: int = 60,
        feedforward: bool = True,
        adapt_gains: bool = True,
        integral_max: float = 0.5,
        max_gain_change: float = 0.5,
        event_triggered: bool = False,
        max_dev: dict | None = None,
        **rls_kw,
    ):
        self.p_nom = p or RobotParams()
        self.dt = dt
        self.update_period = update_period
        self.min_updates = min_updates
        self.feedforward = feedforward
        self.adapt_gains = adapt_gains
        self.integral_max = integral_max
        self.max_gain_change = max_gain_change
        self.event_triggered = event_triggered
        self.dev = {**DEFAULT_MAX_DEV, **(max_dev or {})}
        self.rls = RLSEstimator(self.p_nom, dt, **rls_kw)
        self.K0 = self._design(self.p_nom)
        self.reset()

    # ------------------------------------------------------------------ #
    def _design(self, p: RobotParams) -> np.ndarray:
        A, B = linearize(p)
        Ad, Bd = discretize(A, B, self.dt)
        Ad = np.block([[Ad, np.zeros((4, 1))], [np.array([[self.dt, 0, 0, 0]]), np.eye(1)]])
        Bd = np.vstack([Bd, [[0.0]]])
        names = ["x", "theta", "x_dot", "theta_dot", "int_x"]
        Q = np.diag([1.0 / self.dev[n] ** 2 for n in names])
        R = np.array([[1.0 / self.dev["tau"] ** 2]])
        K, _ = dlqr(Ad, Bd, Q, R)
        return K

    def reset(self) -> None:
        self.rls.reset()
        self.K = self.K0.copy()
        self.p_hat = self.p_nom
        self.int_x = 0.0
        self.tau_prev = 0.0
        self.t_last_design = 0.0
        self.n_implausible = 0
        self.log = {"t": [], "theta": [], "K": [], "t_design": []}

    def _change_seen(self) -> bool:
        """Olay tetiklemeli adaptasyon: kalıcı bir değişim algılanmadıkça nominal
        modelde kalınır. Böylece gürültü kaynaklı yanlı kestirimlerin yavaş
        kayması kazançlara yansımaz."""
        return (not self.event_triggered) or bool(self.rls.change_times)

    def plausible(self, p: RobotParams) -> bool:
        """Fiziksel makullük kapısı: kestirim nominalden makul ölçüde sapabilir.

        Gürültülü/kestirilmiş durumlardan yapılan tanılamada regresör gürültüsü
        (errors-in-variables) Ml'yi sıfıra doğru çeker; artık küçük kalsa bile
        kestirim yanlış olabilir. Bu kapı böyle kestirimlerin kazanca
        dönüşmesini engeller.
        """
        n = self.p_nom
        return (
            0.6 * n.M <= p.M <= 3.0 * n.M
            and 0.6 * n.l <= p.l <= 3.0 * n.l
            and 0.4 * n.J_b <= p.J_b <= 8.0 * n.J_b
        )

    def _trim(self, v_ref: float) -> tuple[float, float]:
        """Sabit hızda (θ_ss, τ_ss): viskoz + (kestirilen) Coulomb ve sabit bozucu."""
        p = self.p_hat
        F0 = 0.0
        if (
            self.feedforward
            and self.rls.n_updates >= self.min_updates
            and self.rls.trustworthy
            and self._change_seen()
            and self.plausible(self.rls.params())
        ):
            F0 = p.c_r * np.tanh(v_ref / _V_EPS) + self.rls.disturbance_force
        tau = (p.b_m / p.r + p.b_r * p.r) * v_ref + p.r * F0
        s = (p.b_r * p.r * v_ref + p.r * F0) / (p.M * p.g * p.l)
        return float(np.arcsin(np.clip(s, -0.5, 0.5))), float(tau)

    def compute(self, t: float, s_hat: np.ndarray, x_ref: float, v_ref: float) -> float:
        self.rls.update(s_hat, self.tau_prev)

        if (
            self.adapt_gains
            and self.rls.n_updates >= self.min_updates
            and self.rls.trustworthy  # model veriyi açıklamıyorsa kazanç değiştirme
            and self._change_seen()
            and t - self.t_last_design >= self.update_period
        ):
            self.t_last_design = t
            p_new = self.rls.params()
            if not self.plausible(p_new):
                self.n_implausible += 1
                p_new = None
            try:
                if p_new is None:
                    raise ValueError("fiziksel olarak makul olmayan kestirim")
                K_new = self._design(p_new)
                # Kazanç değişim hızı sınırı (ani kazanç sıçramalarını önler)
                ratio = np.max(np.abs(K_new - self.K) / (np.abs(self.K) + 1e-9))
                if ratio > self.max_gain_change:
                    K_new = self.K + (K_new - self.K) * (self.max_gain_change / ratio)
                self.K = K_new
                self.p_hat = p_new
                self.log["t_design"].append(t)
            except (np.linalg.LinAlgError, ValueError):
                pass

        th_ss, tau_ss = self._trim(v_ref)
        e = np.asarray(s_hat, dtype=float) - np.array([x_ref, th_ss, v_ref, 0.0])
        self.int_x = float(np.clip(self.int_x + e[0] * self.dt, -self.integral_max, self.integral_max))
        e = np.append(e, self.int_x)
        tau = tau_ss - float((self.K @ e)[0])
        tau = float(np.clip(tau, -self.p_nom.tau_max, self.p_nom.tau_max))
        self.tau_prev = tau

        self.log["t"].append(t)
        self.log["theta"].append(self.rls.theta.copy())
        self.log["K"].append(self.K[0].copy())
        return tau

    @staticmethod
    def param_names() -> tuple[str, ...]:
        return PARAM_NAMES
