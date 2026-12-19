"""İP3 deneyleri: durum kestirimcilerinin karşılaştırılması.

Tüm koşularda kontrolcü LQR'dır ve gerçek sensör modeli (IMU + enkoder) kullanılır.

    python simulation/run_estimation.py

Çıktılar (results/):
    estimation_metrics.md/.csv   kestirimci × gecikme tablosu
    kestirim_zaman.png           D2 hareketinde θ ve ẋ kestirimleri
    sweep_delay_estimator.png    gecikme taraması: kestirimcilerin gecikme toleransı
"""

from __future__ import annotations

import csv
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from sbr.controllers import LQRController  # noqa: E402
from sbr.estimation import ComplementaryFilter, KalmanFilter  # noqa: E402
from sbr.metrics import compute_metrics  # noqa: E402
from sbr.params import RobotParams  # noqa: E402
from sbr.plotting import plot_panels, plot_sweep, series_style  # noqa: E402
from sbr.scenarios import make_scenario  # noqa: E402
from sbr.sensors import SensorSuite  # noqa: E402
from sbr.simulator import SimConfig, simulate  # noqa: E402

P = RobotParams()
CFG = SimConfig()
DT = CFG.ctrl_dt


def estimators(delay_s: float) -> dict:
    """Karşılaştırılan kestirimciler (gecikme telafili olanlar gecikmeyi bilir)."""
    out = {
        "CF": lambda: ComplementaryFilter(P, DT),
        "KF-tilt": lambda: KalmanFilter(P, DT, acc_model="tilt"),
        "KF": lambda: KalmanFilter(P, DT),
        "EKF": lambda: KalmanFilter(P, DT, nonlinear=True),
    }
    if delay_s > 0:
        out["KF+GT"] = lambda: KalmanFilter(P, DT, delay_comp=delay_s)
        out["EKF+GT"] = lambda: KalmanFilter(P, DT, nonlinear=True, delay_comp=delay_s)
    return out


def est_errors(res) -> np.ndarray:
    ci = res.ctrl_idx
    e = res.s_meas[ci] - res.s[ci]
    return np.sqrt(np.mean(e**2, axis=0))


def late_p2p(res, window=1.5) -> float:
    if res.fallen:
        return float("nan")
    return float(np.ptp(np.degrees(res.s[res.t > res.t[-1] - window, 1])))


def fmt(v):
    if isinstance(v, str):
        return v
    if isinstance(v, bool):
        return "EVET" if v else "hayır"
    return "—" if v != v else f"{v:.3f}"


def table(out: Path) -> None:
    rows = []
    for delay_ms in (0.0, 10.0, 20.0):
        sc = make_scenario("D6", delay_ms=delay_ms, noise_scale=0.0, t_end=8.0)
        for name, make in estimators(delay_ms * 1e-3).items():
            res = simulate(LQRController(P, DT), sc, CFG, estimator=make(), sensors=SensorSuite())
            rm = est_errors(res)
            m = compute_metrics(res)
            row = {
                "gecikme_ms": delay_ms,
                "kestirimci": res.estimator,
                "düştü": res.fallen,
                "θ_RMSE_deg": float(np.degrees(rm[1])),
                "θ̇_RMSE_rad_s": float(rm[3]),
                "x_RMSE_mm": float(rm[0] * 1e3),
                "ẋ_RMSE_m_s": float(rm[2]),
                "salınım_p2p_deg": late_p2p(res),
                "enerji_J": m["energy_J"],
                "doygunluk_pct": m["saturation_pct"],
                "kestirim_us": float(np.mean(res.estimate_time) * 1e6),
            }
            rows.append(row)
            print("  ".join(f"{k}={fmt(v)}" for k, v in row.items()))
    with open(out / "estimation_metrics.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    hdr = ["Gecikme [ms]", "Kestirimci", "Düştü mü", "θ RMSE [°]", "θ̇ RMSE [rad/s]", "x RMSE [mm]",
           "ẋ RMSE [m/s]", "Kalıcı salınım p2p [°]", "Enerji [J]", "Doygunluk [%]", "Kestirim süresi [µs]"]
    with open(out / "estimation_metrics.md", "w", encoding="utf-8") as f:
        f.write("# İP3 — Durum kestirimi karşılaştırması\n\n")
        f.write("Senaryo: D6 (5° başlangıç eğimi, 2.5 s'de 3 N itme), 8 s, LQR, gerçek sensör modeli "
                "(jiroskop sapması 0.02 rad/s, gürültüler `SensorSpec`). `GT` = gecikme telafisi. "
                "Salınım p2p: son 1.5 s'deki θ tepe-tepe genliği.\n\n")
        f.write("| " + " | ".join(hdr) + " |\n|" + "---|" * len(hdr) + "\n")
        for r in rows:
            f.write("| " + " | ".join(fmt(v) if not isinstance(v, str) else v for v in r.values()) + " |\n")
    print(f"→ {out / 'estimation_metrics.md'}")


def time_plot(out: Path) -> None:
    """D2 hareketinde kestirimlerin zaman cevabı.

    Adil karşılaştırma için robot TEK bir yörüngede (gerçek durumla kontrol)
    sürülür; üç kestirimci aynı sensör verisi üzerinde paralel çalışır ve
    kontrol döngüsüne katılmaz.
    """
    from sbr.dynamics import state_derivative

    sc = make_scenario("D2")
    res = simulate(LQRController(P, DT), sc, CFG)  # ideal ölçüm, gürültüsüz
    ci = res.ctrl_idx
    sensors = SensorSuite()
    rng = np.random.default_rng(0)
    Y = []
    for k, i in enumerate(ci):
        tau_before = res.tau[i - 1] if i > 0 else 0.0
        sd = state_derivative(res.s[i], tau_before, P, res.F_d[i], res.alpha[i])
        Y.append(sensors.measure(res.s[i], sd, res.alpha[i], P, rng))
    names = ["CF", "KF-tilt", "KF"]
    makers = estimators(0.0)
    t = res.t[ci]
    th_panel = [(t, np.degrees(res.s[ci, 1]), "Gerçek", None)]
    v_panel = [(t, res.s[ci, 2], "Gerçek", None)]
    e_panel = []
    for j, n in enumerate(names):
        est = makers[n]()
        est.reset()
        S_hat = np.array([est.update(t[k], Y[k], res.tau_cmd[ci[k - 1]] if k > 0 else 0.0)
                          for k in range(len(ci))])
        st = series_style(j)
        th_panel.append((t, np.degrees(S_hat[:, 1]), n, st))
        v_panel.append((t, S_hat[:, 2], n, st))
        e_panel.append((t, np.degrees(S_hat[:, 1] - res.s[ci, 1]), n, st))
        rmse = np.degrees(np.sqrt(np.mean((S_hat[20:, 1] - res.s[ci[20:], 1]) ** 2)))
        print(f"  {n:8s} θ RMSE (aynı yörünge, D2) = {rmse:.2f}°")
    path = plot_panels(
        [("θ [°]", th_panel), ("θ kestirim hatası [°]", e_panel), ("ẋ [m/s]", v_panel)],
        "D2 hareketinde durum kestirimi (aynı yörünge, kestirimciler döngü dışında)",
        out / "kestirim_zaman.png",
        events=sc.events,
    )
    print(f"→ {path}")


def soft_lqr():
    """Daha yumuşak LQR: tork ağırlığı yüksek → en hızlı kutup −161 yerine ≈ −30 rad/s."""
    c = LQRController(P, DT, max_dev={"tau": 0.1, "theta_dot": 2.0})
    c.name = "LQR-yumuşak"
    return c


def robustness_table(out: Path) -> None:
    """Gecikme 10 ms varsayılırken gerçek gecikme farklıysa ne olur?"""
    delays = [0.0, 5.0, 10.0, 15.0, 20.0]
    combos = [
        ("LQR", lambda: LQRController(P, DT), "KF+GT", lambda: KalmanFilter(P, DT, delay_comp=0.01)),
        ("LQR", lambda: LQRController(P, DT), "KF-tilt+GT", lambda: KalmanFilter(P, DT, delay_comp=0.01, acc_model="tilt")),
        ("LQR-yumuşak", soft_lqr, "KF+GT", lambda: KalmanFilter(P, DT, delay_comp=0.01)),
        ("LQR-yumuşak", soft_lqr, "KF-tilt+GT", lambda: KalmanFilter(P, DT, delay_comp=0.01, acc_model="tilt")),
    ]
    lines = []
    for cname, mc, ename, me in combos:
        cells = []
        for d in delays:
            sc = make_scenario("D6", delay_ms=d, noise_scale=0.0, t_end=8.0)
            res = simulate(mc(), sc, CFG, estimator=me(), sensors=SensorSuite())
            if res.fallen:
                cells.append("**düştü**")
            else:
                cells.append(f"{np.degrees(est_errors(res)[1]):.2f}° / {late_p2p(res):.1f}°")
        lines.append(f"| {cname} | {ename} | " + " | ".join(cells) + " |")
        print(lines[-1])
    with open(out / "estimation_robustness.md", "w", encoding="utf-8") as f:
        f.write("# İP3 — Gecikme varsayımı yanlış olduğunda sağlamlık\n\n")
        f.write("Kestirimci gecikmeyi **10 ms** varsayıyor; gerçek gecikme sütunlarda. "
                "Hücre: θ kestirim RMSE / son 1.5 s θ tepe-tepe salınımı. Senaryo D6, 8 s.\n\n")
        f.write("| Kontrolcü | Kestirimci | " + " | ".join(f"{d:g} ms" for d in delays) + " |\n")
        f.write("|---|---|" + "---|" * len(delays) + "\n")
        f.write("\n".join(lines) + "\n")
    print(f"→ {out / 'estimation_robustness.md'}")


def _sweep(out: Path, variants: dict, fname: str, title: str) -> None:
    delays = np.arange(0, 42.5, 2.5)
    series, fallen = {}, {}
    rows = []
    for name, make in variants.items():
        ys, fs = [], []
        for d in delays:
            sc = make_scenario("D6", delay_ms=float(d), noise_scale=0.0, t_end=8.0)
            est = make(d)
            if est is None:
                res = simulate(LQRController(P, DT), sc, CFG)
            else:
                res = simulate(LQRController(P, DT), sc, CFG, estimator=est, sensors=SensorSuite())
            y = late_p2p(res)
            ys.append(y)
            fs.append(res.fallen)
            rows.append({"varyant": name, "gecikme_ms": float(d), "p2p_deg": y, "düştü": res.fallen})
        ys, fs = np.array(ys, float), np.array(fs)
        finite = ys[np.isfinite(ys)]
        top = (finite.max() if finite.size else 1.0) * 1.1
        series[name] = np.where(fs | ~np.isfinite(ys), top, ys)
        fallen[name] = fs
        ff = delays[fs][0] if fs.any() else None
        print(f"{name:24s} ilk düşme: {ff}")
    path = plot_sweep(delays, series, fallen, "Algılama gecikmesi [ms]", "Son 1.5 s θ tepe-tepe [°]",
                      title, out / f"{fname}.png", threshold=1.0, threshold_label="1° kabul sınırı")
    with open(out / f"{fname}.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    print(f"→ {path}")


def delay_sweeps(out: Path) -> None:
    _sweep(
        out,
        {
            "İdeal ölçüm": lambda d: None,
            "CF": lambda d: ComplementaryFilter(P, DT),
            "KF+GT": lambda d: KalmanFilter(P, DT, delay_comp=d * 1e-3),
            "KF-tilt+GT": lambda d: KalmanFilter(P, DT, delay_comp=d * 1e-3, acc_model="tilt"),
        },
        "sweep_delay_estimator",
        "LQR + kestirimci, gecikme biliniyor (× = düştü)",
    )
    _sweep(
        out,
        {
            "KF+GT (10 ms varsayım)": lambda d: KalmanFilter(P, DT, delay_comp=0.010),
            "KF-tilt+GT (10 ms varsayım)": lambda d: KalmanFilter(P, DT, delay_comp=0.010, acc_model="tilt"),
        },
        "sweep_delay_mismatch",
        "LQR + kestirimci, gecikme 10 ms varsayılıyor (× = düştü)",
    )


def main() -> int:
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    out = ROOT / "results"
    out.mkdir(exist_ok=True)
    table(out)
    time_plot(out)
    robustness_table(out)
    delay_sweeps(out)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
