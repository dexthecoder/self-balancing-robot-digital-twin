"""Digital Twin: modelin robotun davranışını ne kadar iyi öngördüğünün ölçülmesi — İP6.

Twin, robotun fiziksel modelidir (İP1) ve gerçek robotla aynı komutları alarak
onun gelecekteki durumunu öngörür. Doğrulama iki seviyede yapılır:

1. k-adım-ileri öngörü hatası (açık çevrim)
   Her t_k anında twin, gözlenen durumdan başlatılır ve kayıtlı komut torkları
   ile h saniye ileri simüle edilir; öngörü, robotun t_k + h anındaki gözlenen
   durumu ile karşılaştırılır. Kararsız bir sistemde (kutup +12.6 rad/s) serbest
   (uzun ufuklu) simülasyon hatası e^{λh} ile büyüdüğünden anlamlı değildir;
   bu yüzden kısa ufuklu öngörü hatası standart doğrulama ölçüsüdür.

2. Kapalı çevrim twin (tasarım aracı olarak)
   Twin aynı kontrolcü ve senaryo ile çalıştırılır; öngörülen performans
   metrikleri gerçek robotun metrikleriyle karşılaştırılır ("sim-to-real" farkı).

Hata ölçüleri
   RMSE(h)       : öngörü hatasının karesel ortalamasının kökü
   NRMSE / uyum  : fit = 100 · (1 − ‖y − ŷ‖ / ‖y − ȳ‖)  [%]  (100 = mükemmel)
"""

from __future__ import annotations

import numpy as np

from .dynamics import rk4_step, relative_wheel_speed, state_derivative
from .params import RobotParams
from .simulator import SimResult, motor_torque_limit


class DigitalTwin:
    def __init__(self, p: RobotParams, ctrl_dt: float = 5e-3, substeps: int = 5, linear: bool = False):
        self.p = p
        self.ctrl_dt = ctrl_dt
        self.substeps = substeps
        self.linear = linear
        if linear:
            from .dynamics import linearize

            self.A, self.B = linearize(p)

    def _f(self, s, tau):
        if self.linear:
            return self.A @ s + self.B[:, 0] * tau
        return state_derivative(s, tau, self.p)

    def step(self, s: np.ndarray, tau_cmd: float) -> np.ndarray:
        """Bir kontrol periyodu ileri (ZOH tork, twin'in kendi tork sınırıyla)."""
        h = self.ctrl_dt / self.substeps
        for _ in range(self.substeps):
            tau = motor_torque_limit(tau_cmd, relative_wheel_speed(s, self.p), self.p)
            if self.linear:
                k1 = self._f(s, tau)
                k2 = self._f(s + 0.5 * h * k1, tau)
                k3 = self._f(s + 0.5 * h * k2, tau)
                k4 = self._f(s + h * k3, tau)
                s = s + (h / 6) * (k1 + 2 * k2 + 2 * k3 + k4)
            else:
                s = rk4_step(s, tau, self.p, h)
        return s

    def predict(self, s0: np.ndarray, taus: np.ndarray) -> np.ndarray:
        """s0'dan başlayıp taus dizisini uygular; (len(taus)+1, 4) yörünge döndürür."""
        out = np.zeros((len(taus) + 1, 4))
        out[0] = s = np.asarray(s0, dtype=float)
        for i, u in enumerate(taus):
            s = self.step(s, u)
            out[i + 1] = s
        return out


def k_step_errors(
    res: SimResult,
    twin: DigitalTwin | None = None,
    horizons_s=(0.005, 0.025, 0.1, 0.25),
    stride: int = 4,
    observed: str = "true",
    twin_at=None,
    t_range: tuple[float, float] | None = None,
) -> dict:
    """Kayıtlı bir koşu üzerinde twin'in h-ileri öngörü hatalarını hesaplar.

    observed: "true" → gerçek durum (yalnızca model hatası),
              "estimate" → kestirilen durum (model + kestirim hatası, gerçekçi)
    twin_at : t -> DigitalTwin (zamanla güncellenen twin için, ör. RLS ile)
    Dönüş: {h: {"t": başlangıç anları, "err": (n,4) hata, "rmse": (4,), "fit_theta": %}}
    """
    ci = res.ctrl_idx
    S = res.s[ci] if observed == "true" else res.s_meas[ci]
    tau = res.tau_cmd[ci]
    t = res.t[ci]
    steps = [max(1, int(round(h / (twin or twin_at(0.0)).ctrl_dt))) for h in horizons_s]
    H = max(steps)
    out = {h: {"t": [], "err": []} for h in horizons_s}
    for k in range(0, len(ci) - H, stride):
        if t_range is not None and not (t_range[0] <= t[k] < t_range[1]):
            continue
        tw = twin_at(t[k]) if twin_at is not None else twin
        traj = tw.predict(S[k], tau[k : k + H])
        for h, n in zip(horizons_s, steps):
            out[h]["t"].append(t[k])
            out[h]["err"].append(traj[n] - S[k + n])
    for h, n in zip(horizons_s, steps):
        e = np.asarray(out[h]["err"]).reshape(-1, 4)
        out[h]["t"] = np.asarray(out[h]["t"])
        out[h]["err"] = e
        out[h]["rmse"] = np.sqrt(np.mean(e**2, axis=0)) if len(e) else np.full(4, np.nan)
        # Uyum (fit) yüzdesi θ için: hedef sinyal = gözlenen θ(t_k + h)
        idx = np.arange(0, len(ci) - H, stride)
        if t_range is not None:
            idx = idx[(t[idx] >= t_range[0]) & (t[idx] < t_range[1])]
        y = S[idx + n, 1]
        denom = np.linalg.norm(y - y.mean()) if len(y) else np.nan
        out[h]["fit_theta"] = float(100 * (1 - np.linalg.norm(e[:, 1]) / denom)) if denom else np.nan
    return out


def linearization_error(p: RobotParams, theta0_deg, horizon: float = 0.1, dt: float = 5e-3) -> np.ndarray:
    """Doğrusal ve doğrusal olmayan modelin aynı başlangıçtan (θ0, sıfır tork)
    h sonra öngördüğü açı farkı [°]. Doğrusallaştırmanın geçerlilik sınırı."""
    nl = DigitalTwin(p, dt)
    lin = DigitalTwin(p, dt, linear=True)
    n = int(round(horizon / dt))
    out = []
    for th0 in np.atleast_1d(theta0_deg):
        s0 = np.array([0.0, np.radians(th0), 0.0, 0.0])
        a = nl.predict(s0, np.zeros(n))[-1, 1]
        b = lin.predict(s0, np.zeros(n))[-1, 1]
        out.append(np.degrees(b - a))
    return np.asarray(out)
