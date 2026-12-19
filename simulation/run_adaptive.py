"""İP5 deneyleri: çevrim içi sistem tanılama (RLS) ve adaptif LQR.

    python simulation/run_adaptive.py

Çıktılar (results/):
    adaptif_D4.png             ağır yük: LQI vs Adaptif, parametre kestirimleri
    adaptif_D5.png             eğim + Coulomb: bozucu kuvvet ve sürtünme kestirimi
    sweep_payload_adaptive.png yük kütlesi taraması (0.30 m yükseklik)
    adaptive_metrics.md        özet tablo
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from sbr.controllers import LQRController  # noqa: E402
from sbr.controllers.adaptive import AdaptiveLQR  # noqa: E402
from sbr.metrics import compute_metrics  # noqa: E402
from sbr.params import RobotParams  # noqa: E402
from sbr.plotting import CONTROLLER_STYLE, plot_panels, plot_sweep, series_style  # noqa: E402
from sbr.scenarios import make_scenario  # noqa: E402
from sbr.simulator import SimConfig, simulate  # noqa: E402
from sbr.sysid import theta_to_params  # noqa: E402

P = RobotParams()
CFG = SimConfig()
DT = CFG.ctrl_dt
LQI_STYLE = CONTROLLER_STYLE["LQI"]
ADA_STYLE = CONTROLLER_STYLE["Adaptif"]


def fmt(v):
    if isinstance(v, str):
        return v
    if isinstance(v, bool):
        return "EVET" if v else "hayır"
    return "—" if v != v else f"{v:.3f}"


def payload_experiment(out: Path, rows: list) -> None:
    m_p, h_p = 1.0, 0.30
    sc = lambda: make_scenario("D4", payload_kg=m_p, payload_h=h_p)  # noqa: E731
    r_lqi = simulate(LQRController(P, DT, integral=True), sc(), CFG)
    ada = AdaptiveLQR(P, DT)
    r_ada = simulate(ada, sc(), CFG)
    loaded = P.with_payload(m_p, h_p)

    t_log = np.asarray(ada.log["t"])
    est = [theta_to_params(th, P) for th in ada.log["theta"]]
    M_hat = np.array([e.M for e in est])
    l_hat = np.array([e.l for e in est]) * 100
    M_true = np.where(t_log >= 1.0, loaded.M, P.M)
    l_true = np.where(t_log >= 1.0, loaded.l, P.l) * 100
    Kth = np.array([-k[1] for k in ada.log["K"]])

    lqi_lbl = "LQI (sabit)" + (" — düştü" if r_lqi.fallen else "")
    panels = [
        ("θ [°]", [(r_lqi.t, np.degrees(r_lqi.s[:, 1]), lqi_lbl, LQI_STYLE),
                   (r_ada.t, np.degrees(r_ada.s[:, 1]), "Adaptif LQR", ADA_STYLE)]),
        ("x [m]", [(r_ada.t, r_ada.x_ref, "Referans", dict(color="#52514e", linestyle=(0, (4, 3)), linewidth=1.2)),
                   (r_lqi.t, r_lqi.s[:, 0], lqi_lbl, LQI_STYLE),
                   (r_ada.t, r_ada.s[:, 0], "Adaptif LQR", ADA_STYLE)]),
        ("Gövde kütlesi M [kg]", [(t_log, M_true, "Gerçek", None), (t_log, M_hat, "RLS kestirimi", series_style(6))]),
        ("KM yüksekliği l [cm]", [(t_log, l_true, "Gerçek", None), (t_log, l_hat, "RLS kestirimi", series_style(6))]),
        ("θ kazancı |K_θ|", [(t_log, Kth, "Adaptif kazanç", series_style(7))]),
    ]
    events = [(1.0, "+1 kg"), (2.0, "hareket")] + [
        (t, "değişim") for t in ada.rls.change_times
    ]
    path = plot_panels(panels, "İP5 — Ağır yük altında adaptif LQR (D4: +1 kg, 0.30 m)",
                       out / "adaptif_D4.png", events=events, figsize=(8, 11))
    print(f"→ {path}")
    for name, r in (("LQI", r_lqi), ("Adaptif", r_ada)):
        m = compute_metrics(r)
        rows.append(["D4 (+1 kg @ 0.30 m)", name, m["fallen"], m["theta_max_deg"], m["x_err_rms_m"],
                     m["energy_J"], m["compute_mean_us"]])
    p_hat = ada.rls.params()
    rows.append(["  kestirim", f"M̂={p_hat.M:.3f} (gerçek {loaded.M:.3f}) kg, "
                 f"l̂={p_hat.l * 100:.2f} (gerçek {loaded.l * 100:.2f}) cm, "
                 f"Ĵ_b={p_hat.J_b * 1e3:.2f} (gerçek {loaded.J_b * 1e3:.2f})·10⁻³ kg·m²", "", "", "", "", ""])


def slope_experiment(out: Path, rows: list) -> None:
    sc = lambda: make_scenario("D5")  # noqa: E731
    r_lqi = simulate(LQRController(P, DT, integral=True), sc(), CFG)
    ada = AdaptiveLQR(P, DT)
    r_ada = simulate(ada, sc(), CFG)
    t_log = np.asarray(ada.log["t"])
    th = np.asarray(ada.log["theta"])
    # Gerçek değerler: eğim x > 0.3 m'de başlar → d_x = (M+m_w) g sin α
    x_at = np.interp(t_log, r_ada.t, r_ada.s[:, 0])
    dx_true = np.where(x_at > 0.3, (P.M + P.m_w) * P.g * np.sin(np.radians(6.0)), 0.0)
    panels = [
        ("x [m]", [(r_ada.t, r_ada.x_ref, "Referans", dict(color="#52514e", linestyle=(0, (4, 3)), linewidth=1.2)),
                   (r_lqi.t, r_lqi.s[:, 0], "LQI (sabit)", LQI_STYLE),
                   (r_ada.t, r_ada.s[:, 0], "Adaptif LQR", ADA_STYLE)]),
        ("Sabit bozucu kuvvet d_x [N]", [(t_log, dx_true, "Gerçek", None), (t_log, th[:, 6], "RLS kestirimi", series_style(6))]),
        ("Coulomb sürtünmesi c_r [N]", [(t_log, np.full_like(t_log, 0.3), "Gerçek", None),
                                        (t_log, th[:, 5], "RLS kestirimi", series_style(6))]),
    ]
    path = plot_panels(panels, "İP5 — Eğim ve Coulomb sürtünmesinin çevrim içi kestirimi (D5)",
                       out / "adaptif_D5.png", events=sc().events)
    print(f"→ {path}")
    for name, r in (("LQI", r_lqi), ("Adaptif", r_ada)):
        m = compute_metrics(r)
        rows.append(["D5 (6° yokuş, c_r 0.3 N)", name, m["fallen"], m["theta_max_deg"], m["x_err_rms_m"],
                     m["energy_J"], m["compute_mean_us"]])
    rows.append(["  kestirim", f"d̂_x={ada.rls.disturbance_force:.2f} N (gerçek "
                 f"{(P.M + P.m_w) * P.g * np.sin(np.radians(6)):.2f}), ĉ_r={ada.rls.theta[5]:.2f} N (gerçek 0.30), "
                 f"b̂_r={ada.rls.theta[4]:.3f} (gerçek 0.050)", "", "", "", "", ""])


def push_experiment(rows: list) -> None:
    ada = AdaptiveLQR(P, DT)
    r = simulate(ada, make_scenario("D3"), CFG)
    m = compute_metrics(r)
    rows.append(["D3 (5 N itme)", "Adaptif", m["fallen"], m["theta_max_deg"], m["x_err_rms_m"],
                 m["energy_J"], m["compute_mean_us"]])
    th = ada.rls.params()
    rows.append(["  kestirim", f"itme reddedildi ({ada.rls.n_rejected} olay, kalıcı değişim: "
                 f"{len(ada.rls.change_times)}); M̂={th.M:.3f} kg (gerçek {P.M:.3f})", "", "", "", "", ""])


def noise_bias_experiment(rows: list) -> None:
    """Regresör gürültüsü → en küçük kareler kestiriminde yanlılık (errors-in-variables)."""
    for scale in (0.0, 0.5, 1.0):
        ada = AdaptiveLQR(P, DT, adapt_gains=False, feedforward=False)
        sc = make_scenario("D6", delay_ms=0.0, noise_scale=scale, t_end=6.0)
        simulate(ada, sc, CFG)
        p_hat = ada.rls.params()
        rows.append([f"D6 gürültü ×{scale:g} (gecikmesiz)", "RLS (yalnızca kestirim)", False, float("nan"),
                     float("nan"), float("nan"), float("nan")])
        rows.append(["  kestirim", f"M̂={p_hat.M:.3f} kg, l̂={p_hat.l * 100:.2f} cm (gerçek {P.M:.2f} kg, "
                     f"{P.l * 100:.0f} cm); artık RMS {ada.rls.residual_rms:.4f} N·m", "", "", "", "", ""])


def payload_sweep(out: Path) -> None:
    masses = np.arange(0.0, 2.01, 0.25)
    series, fallen = {}, {}
    for name, make in (("LQI", lambda: LQRController(P, DT, integral=True)), ("Adaptif", lambda: AdaptiveLQR(P, DT))):
        ys, fs = [], []
        for m in masses:
            r = simulate(make(), make_scenario("D4", payload_kg=float(m), payload_h=0.30), CFG)
            mm = compute_metrics(r)
            ys.append(mm["x_err_rms_m"])
            fs.append(r.fallen)
        ys, fs = np.array(ys), np.array(fs)
        top = np.max(ys[~fs]) * 1.15 if np.any(~fs) else 0.1
        series[name] = np.where(fs, top, ys)
        fallen[name] = fs
        print(f"{name:8s} ilk düşme: {masses[fs][0] if fs.any() else None} kg")
    path = plot_sweep(masses, series, fallen, "Eklenen yük [kg] (0.30 m yükseklikte)", "Konum hatası RMS [m]",
                      "Yük taraması — sabit LQI vs adaptif LQR (× = düştü)", out / "sweep_payload_adaptive.png")
    print(f"→ {path}")


def main() -> int:
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    out = ROOT / "results"
    out.mkdir(exist_ok=True)
    rows: list = []
    payload_experiment(out, rows)
    slope_experiment(out, rows)
    push_experiment(rows)
    noise_bias_experiment(rows)
    payload_sweep(out)
    hdr = ["Deney", "Kontrolcü", "Düştü mü", "θ maks [°]", "Konum RMS [m]", "Enerji [J]", "Hesaplama [µs]"]
    with open(out / "adaptive_metrics.md", "w", encoding="utf-8") as f:
        f.write("# İP5 — Sistem tanılama ve adaptif kontrol\n\n")
        f.write("Kontrolcüler nominal modelle başlar; tesis senaryoda değişir. "
                "\"kestirim\" satırları RLS'nin koşu sonundaki parametre kestirimleridir.\n\n")
        f.write("| " + " | ".join(hdr) + " |\n|" + "---|" * len(hdr) + "\n")
        for r in rows:
            f.write("| " + " | ".join(fmt(v) for v in r) + " |\n")
    print(f"→ {out / 'adaptive_metrics.md'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
