"""İP6 deneyleri: Digital Twin doğrulaması.

    python simulation/run_digital_twin.py

Sorular
  S1  Twin, robotun davranışını hangi ufukta ne doğrulukla öngörüyor?
  S2  Hangi modellenmemiş etki twin'i ne kadar bozuyor?
  S3  Model güncelleme (RLS) ne zaman fayda sağlıyor, ne zaman sağlamıyor?
  S4  Doğrusallaştırılmış model hangi açıdan sonra yetersiz kalıyor?
  S5  Twin çevrim içi güncellenirse yük değişiminden sonra öngörü hatası düşüyor mu?

Çıktılar (results/): dt_*.png, dt_metrics.md
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

import matplotlib.pyplot as plt  # noqa: E402

from sbr.controllers import LQRController  # noqa: E402
from sbr.controllers.adaptive import AdaptiveLQR  # noqa: E402
from sbr.digital_twin import DigitalTwin, k_step_errors, linearization_error  # noqa: E402
from sbr.params import REAL_ROBOT, RobotParams  # noqa: E402
from sbr.plotting import SURFACE, TEXT, TEXT_2, apply_theme, plot_panels, series_style  # noqa: E402
from sbr.scenarios import make_scenario  # noqa: E402
from sbr.simulator import SimConfig, simulate  # noqa: E402
from sbr.sysid import RLSEstimator, theta_to_params  # noqa: E402

P = RobotParams()
CFG = SimConfig()
DT = CFG.ctrl_dt
HORIZONS = (0.005, 0.025, 0.05, 0.1, 0.25)

VARIANTS = {
    "Özdeş tesis": P,
    "Yük +0.4 kg": P.with_payload(0.4, 0.25),
    "Coulomb 0.3 N": P.replace(c_r=0.3),
    "Viskoz ×2": P.replace(b_m=2 * P.b_m, b_r=2 * P.b_r),
    "Motor gecikmesi 15 ms": P.replace(motor_tc=0.015),
    "Gerçek robot": REAL_ROBOT,
}


def run_on(plant: RobotParams):
    """D2 hareketi (uyarım zengin) nominal LQI ile, verilen tesiste."""
    sc = make_scenario("D2", base=plant)
    return simulate(LQRController(P, DT, integral=True), sc, CFG)


def identify(res) -> RobotParams:
    """Aynı koşunun verisiyle RLS (çevrimdışı) → güncellenmiş twin parametreleri."""
    rls = RLSEstimator(P, DT)
    ci = res.ctrl_idx
    for k, i in enumerate(ci):
        rls.update(res.s[i], res.tau_cmd[ci[k - 1]] if k > 0 else 0.0)
    return rls.params()


def save_bar(categories, values: dict, ylabel, title, path):
    apply_theme()
    fig, ax = plt.subplots(figsize=(8, 3.8))
    n = len(values)
    w = 0.8 / n
    x = np.arange(len(categories))
    for i, (name, v) in enumerate(values.items()):
        st = series_style(i)
        bars = ax.bar(x + (i - (n - 1) / 2) * w, v, width=w * 0.92, color=st["color"], label=name,
                      edgecolor=SURFACE, linewidth=1.0)
        for b, val in zip(bars, v):
            ax.annotate(f"{val:.2f}", (b.get_x() + b.get_width() / 2, b.get_height()), ha="center",
                        va="bottom", fontsize=7, color=TEXT_2, xytext=(0, 2), textcoords="offset points")
    ax.set_xticks(x, categories, rotation=12)
    ax.set_ylabel(ylabel)
    ax.set_title(title, loc="left")
    ax.legend(loc="upper left")
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)
    print(f"→ {path}")


def horizon_plot(errs: dict, path):
    apply_theme()
    fig, ax = plt.subplots(figsize=(7.5, 4))
    hs = np.array(HORIZONS) * 1e3
    for i, (name, e) in enumerate(errs.items()):
        if name == "Özdeş tesis":
            continue
        y = [np.degrees(e[h]["rmse"][1]) for h in HORIZONS]
        ax.plot(hs, y, marker="o", markersize=5, label=name, **series_style(i), markeredgecolor=SURFACE)
    # Kararsız kutup referansı: hata ∝ e^{λh}
    lam = 12.56
    ref = np.degrees(errs["Gerçek robot"][0.025]["rmse"][1]) * np.exp(lam * (hs / 1e3 - 0.025))
    ax.plot(hs, ref, color=TEXT_2, linestyle=":", linewidth=1.2, label="∝ e^{λh}, λ = 12.6 rad/s")
    ax.set_yscale("log")
    ax.set_xlabel("Öngörü ufku h [ms]")
    ax.set_ylabel("θ öngörü RMSE [°] (log)")
    ax.set_title("Twin öngörü hatasının ufukla büyümesi (nominal twin)", loc="left")
    ax.legend(loc="lower right", fontsize=8)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)
    print(f"→ {path}")


def linearization_plot(path):
    apply_theme()
    th0 = np.arange(0, 46, 2.5)
    fig, ax = plt.subplots(figsize=(7, 3.6))
    for i, h in enumerate((0.05, 0.1, 0.2)):
        e = np.abs(linearization_error(P, th0, horizon=h))
        ax.plot(th0, e, marker="o", markersize=4, label=f"h = {h * 1e3:.0f} ms", **series_style(i),
                markeredgecolor=SURFACE)
    ax.axhline(1.0, color=TEXT_2, linestyle=":", linewidth=1)
    ax.annotate("1° fark", (0, 1.0), fontsize=8, color=TEXT_2, xytext=(2, 3), textcoords="offset points")
    ax.set_xlabel("Başlangıç açısı θ₀ [°] (sıfır tork)")
    ax.set_ylabel("Doğrusal − doğrusal olmayan θ [°]")
    ax.set_title("Doğrusallaştırmanın geçerlilik sınırı", loc="left")
    ax.legend(loc="upper left")
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)
    print(f"→ {path}")
    return th0, np.abs(linearization_error(P, th0, horizon=0.1))


def online_twin_plot(path):
    """S5: D4 ağır yük, adaptif kontrolcünün RLS'i twin'i de günceller."""
    sc = make_scenario("D4", payload_kg=1.0, payload_h=0.30)
    ada = AdaptiveLQR(P, DT)
    res = simulate(ada, sc, CFG)
    t_log = np.asarray(ada.log["t"])
    thetas = np.asarray(ada.log["theta"])

    def twin_at(t):
        k = min(np.searchsorted(t_log, t), len(t_log) - 1)
        return DigitalTwin(theta_to_params(thetas[k], P), DT)

    h = 0.1
    e_nom = k_step_errors(res, DigitalTwin(P, DT), horizons_s=(h,), stride=2)[h]
    e_upd = k_step_errors(res, twin_at=twin_at, horizons_s=(h,), stride=2)[h]

    def rolling(t, e, w=0.25):
        out = np.zeros_like(t)
        for i, ti in enumerate(t):
            m = (t > ti - w) & (t <= ti)
            out[i] = np.sqrt(np.mean(np.degrees(e[m, 1]) ** 2))
        return out

    panels = [
        ("θ [°]", [(res.t, np.degrees(res.s[:, 1]), "Robot (adaptif LQR)", series_style(4))]),
        ("100 ms öngörü hatası θ [°]\n(0.25 s kayan RMS)", [
            (e_nom["t"], rolling(e_nom["t"], e_nom["err"]), "Nominal twin", series_style(0)),
            (e_upd["t"], rolling(e_upd["t"], e_upd["err"]), "RLS ile güncellenen twin", series_style(1)),
        ]),
    ]
    events = [(1.0, "yük"), (2.0, "hareket")] + [(t, "değişim") for t in ada.rls.change_times]
    plot_panels(panels, "Çevrim içi güncellenen Digital Twin (D4: +1 kg, 0.30 m)", path, events=events,
                figsize=(8, 5.5))
    print(f"→ {path}")
    after = e_nom["t"] > 3.5
    return (np.degrees(np.sqrt(np.mean(e_nom["err"][after, 1] ** 2))),
            np.degrees(np.sqrt(np.mean(e_upd["err"][after, 1] ** 2))))


def main() -> int:
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    out = ROOT / "results"
    out.mkdir(exist_ok=True)
    nominal_twin = DigitalTwin(P, DT)

    errs_nom, errs_upd, identified = {}, {}, {}
    for name, plant in VARIANTS.items():
        res = run_on(plant)
        errs_nom[name] = k_step_errors(res, nominal_twin, HORIZONS)
        p_id = identify(res)
        identified[name] = p_id
        errs_upd[name] = k_step_errors(res, DigitalTwin(p_id, DT), HORIZONS)
        print(f"{name:22s} θ RMSE@100ms nominal {np.degrees(errs_nom[name][0.1]['rmse'][1]):.3f}°  "
              f"güncel {np.degrees(errs_upd[name][0.1]['rmse'][1]):.3f}°")

    horizon_plot(errs_nom, out / "dt_ufuk.png")
    cats = [c for c in VARIANTS if c != "Özdeş tesis"]
    save_bar(cats, {
        "Nominal twin": [np.degrees(errs_nom[c][0.1]["rmse"][1]) for c in cats],
        "RLS ile güncellenen twin": [np.degrees(errs_upd[c][0.1]["rmse"][1]) for c in cats],
    }, "θ öngörü RMSE @ 100 ms [°]", "Model güncellemenin etkisi: hangi uyumsuzlukta fayda sağlıyor?",
        out / "dt_guncelleme.png")
    th0, lin_err = linearization_plot(out / "dt_dogrusallastirma.png")
    nom_after, upd_after = online_twin_plot(out / "dt_cevrimici.png")

    with open(out / "dt_metrics.md", "w", encoding="utf-8") as f:
        f.write("# İP6 — Digital Twin doğrulaması\n\n")
        f.write("Twin: nominal parametreli doğrusal olmayan model (İP1). Veri: D2 hareketi, nominal LQI, "
                "her satırdaki tesiste. Hata, twin'in gözlenen durumdan başlatılıp kayıtlı komutlarla "
                "h ileri öngördüğü θ ile gerçek θ arasındadır. Uyum (fit) = 100·(1 − ‖e‖/‖y − ȳ‖).\n\n")
        f.write("## S1–S3: Öngörü hatası, nominal ve güncellenmiş twin\n\n")
        f.write("| Tesis | " + " | ".join(f"θ RMSE @{h * 1e3:g} ms [°]" for h in HORIZONS)
                + " | Uyum @100 ms [%] | Güncel twin θ RMSE @100 ms [°] | Güncel twin uyum @100 ms [%] |\n")
        f.write("|---|" + "---|" * (len(HORIZONS) + 3) + "\n")
        for name in VARIANTS:
            en, eu = errs_nom[name], errs_upd[name]
            f.write(f"| {name} | " + " | ".join(f"{np.degrees(en[h]['rmse'][1]):.4f}" for h in HORIZONS)
                    + f" | {en[0.1]['fit_theta']:.1f} | {np.degrees(eu[0.1]['rmse'][1]):.4f} | "
                    f"{eu[0.1]['fit_theta']:.1f} |\n")
        f.write("\n**RLS ile tanılanan parametreler** (gerçek değerler parantez içinde)\n\n")
        f.write("| Tesis | M [kg] | l [cm] | J_b [10⁻³ kg·m²] | b_m [10⁻³] | b_r | c_r [N] |\n|---|---|---|---|---|---|---|\n")
        for name, pl in VARIANTS.items():
            q = identified[name]
            f.write(f"| {name} | {q.M:.3f} ({pl.M:.3f}) | {q.l * 100:.2f} ({pl.l * 100:.2f}) | "
                    f"{q.J_b * 1e3:.2f} ({pl.J_b * 1e3:.2f}) | {q.b_m * 1e3:.2f} ({pl.b_m * 1e3:.2f}) | "
                    f"{q.b_r:.3f} ({pl.b_r:.3f}) | {q.c_r:.3f} ({pl.c_r:.3f}) |\n")
        f.write("\n## S4: Doğrusallaştırma hatası (h = 100 ms, sıfır tork)\n\n| θ₀ [°] | Fark [°] |\n|---|---|\n")
        for a, b in zip(th0, lin_err):
            if a % 5 == 0:
                f.write(f"| {a:g} | {b:.3f} |\n")
        f.write("\n## S5: Çevrim içi güncellenen twin (D4, +1 kg @ 0.30 m, t > 3.5 s)\n\n")
        f.write(f"- Nominal twin 100 ms θ öngörü RMSE: **{nom_after:.3f}°**\n")
        f.write(f"- RLS ile güncellenen twin: **{upd_after:.3f}°**\n")
    print(f"→ {out / 'dt_metrics.md'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
