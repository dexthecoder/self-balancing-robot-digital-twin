"""Doğrusal Model Öngörülü Kontrol (MPC) — İP4.

Hata koordinatlarında (e = s − s_ref, δτ = τ − τ_ss) ayrık doğrusal model ile
N adımlık öngörü yapılır ve her kontrol periyodunda bir QP çözülür:

    min  Σ_{k<N} ( e_kᵀ Q e_k + R δτ_k² + ρ σ_k ) + e_Nᵀ P e_N
    s.t. e_{k+1} = Ad e_k + Bd δτ_k
         |τ_k| ≤ τ_max                                  (tork sınırı)
         τ_k ≤  τ_max (1 − ω_k/ω_max)                   (tork–hız eğrisi, ileri)
         τ_k ≥ −τ_max (1 + ω_k/ω_max)                   (tork–hız eğrisi, geri)
         |θ_k| ≤ θ_max + σ_k,  σ_k ≥ 0                  (esnek açı kısıtı)

* Q, R LQR/LQI ile aynı (Bryson); terminal ağırlık P ayrık Riccati çözümüdür.
  Böylece kısıtlar aktif değilken MPC ≡ LQI olur ve karşılaştırma yalnızca
  kısıt yönetiminin etkisini ölçer.
* integral=True: konum hatası integrali ek durumdur (LQI ile aynı, kalıcı hatasız).
* Çözücü: CVXPY + OSQP, parametreli (DPP) problem → yalnızca sayısal çözüm her
  adımda tekrarlanır. Çözüm başarısızsa LQR kazancıyla yedek kontrol uygulanır.
"""

from __future__ import annotations

import warnings

import numpy as np

from ..dynamics import discretize, linearize, steady_velocity_trim
from ..params import RobotParams
from .lqr import DEFAULT_MAX_DEV, dlqr

try:
    import cvxpy as cp
except ImportError:  # pragma: no cover
    cp = None


class MPCController:
    def __init__(
        self,
        p: RobotParams | None = None,
        dt: float = 5e-3,
        horizon: int = 20,
        integral: bool = True,
        theta_max: float = np.radians(20.0),
        slack_weight: float = 1e4,
        max_dev: dict | None = None,
        integral_max: float = 0.5,
        torque_speed: bool = True,
        solver: str = "OSQP",
    ):
        if cp is None:
            raise ImportError("MPC için cvxpy gereklidir: pip install cvxpy")
        self.p = p or RobotParams()
        self.dt = dt
        self.N = horizon
        self.integral = integral
        self.integral_max = integral_max
        self.solver = solver
        self.name = "MPC"
        self.log: dict = {"solve_status": [], "active": []}

        dev = {**DEFAULT_MAX_DEV, **(max_dev or {})}
        A, B = linearize(self.p)
        Ad, Bd = discretize(A, B, dt)
        names = ["x", "theta", "x_dot", "theta_dot"]
        if integral:
            Ad = np.block([[Ad, np.zeros((4, 1))], [np.array([[dt, 0, 0, 0]]), np.eye(1)]])
            Bd = np.vstack([Bd, [[0.0]]])
            names.append("int_x")
        n = Ad.shape[0]
        Q = np.diag([1.0 / dev[k] ** 2 for k in names])
        R = np.array([[1.0 / dev["tau"] ** 2]])
        self.K, P = dlqr(Ad, Bd, Q, R)
        self.n = n

        # --- Parametreli QP ---
        N = horizon
        self.e0 = cp.Parameter(n)
        self.tau_ss = cp.Parameter()
        self.th_ss = cp.Parameter()
        self.v_ss = cp.Parameter()  # referans hız (ω_rel trim'i için)
        E = cp.Variable((n, N + 1))
        dU = cp.Variable(N)
        sig = cp.Variable(N, nonneg=True)
        pm = self.p
        cost = 0
        cons = [E[:, 0] == self.e0]
        Qh = np.linalg.cholesky(Q + 1e-12 * np.eye(n)).T  # ‖Qh e‖² = eᵀQe (DPP uyumlu)
        Ph = np.linalg.cholesky(P + 1e-12 * np.eye(n)).T
        for k in range(N):
            cost += cp.sum_squares(Qh @ E[:, k]) + R[0, 0] * cp.square(dU[k]) + slack_weight * sig[k]
            cons.append(E[:, k + 1] == Ad @ E[:, k] + Bd[:, 0] * dU[k])
            tau_k = self.tau_ss + dU[k]
            cons += [tau_k <= pm.tau_max, tau_k >= -pm.tau_max]
            if torque_speed:
                # ω_rel = ẋ/r − θ̇ (referans + hata)
                w_k = (self.v_ss + E[2, k]) / pm.r - E[3, k]
                cons += [
                    tau_k <= pm.tau_max * (1 - w_k / pm.omega_max),
                    tau_k >= -pm.tau_max * (1 + w_k / pm.omega_max),
                ]
            th_k = self.th_ss + E[1, k + 1]
            cons += [th_k <= theta_max + sig[k], th_k >= -theta_max - sig[k]]
        cost += cp.sum_squares(Ph @ E[:, N])
        self.prob = cp.Problem(cp.Minimize(cost), cons)
        self.dU = dU
        self.reset()

    def reset(self) -> None:
        self.int_x = 0.0
        self.log = {"solve_status": [], "active": []}

    def compute(self, t: float, s_hat: np.ndarray, x_ref: float, v_ref: float) -> float:
        th_ss, tau_ss = steady_velocity_trim(self.p, v_ref)
        e = np.asarray(s_hat, dtype=float) - np.array([x_ref, th_ss, v_ref, 0.0])
        if self.integral:
            self.int_x = float(np.clip(self.int_x + e[0] * self.dt, -self.integral_max, self.integral_max))
            e = np.append(e, self.int_x)
        self.e0.value = e
        self.tau_ss.value = tau_ss
        self.th_ss.value = th_ss
        self.v_ss.value = v_ref
        try:
            with warnings.catch_warnings():
                warnings.simplefilter("ignore")  # "optimal_inaccurate" uyarısı: durum ayrıca kaydedilir
                self.prob.solve(solver=self.solver, warm_start=True, verbose=False)
            ok = self.prob.status in ("optimal", "optimal_inaccurate") and self.dU.value is not None
        except Exception:  # çözücü hatası → yedek
            ok = False
        if ok:
            du = float(self.dU.value[0])
        else:
            du = -float((self.K @ e)[0])
        self.log["solve_status"].append(ok)
        lqr_du = -float((self.K @ e)[0])
        self.log["active"].append(abs(du - lqr_du) > 1e-3)  # kısıtlar sonucu değiştirdi mi
        tau = tau_ss + du
        return float(np.clip(tau, -self.p.tau_max, self.p.tau_max))
