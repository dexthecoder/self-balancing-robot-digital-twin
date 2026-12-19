"""İP7: Entegre sistem ve Digital Twin'in tasarım aracı olarak doğrulanması.

Tam zincir:  IMU + enkoder (5 ms gecikme) → KF-tilt + gecikme telafisi → kontrolcü → tesis

Her kontrolcü × senaryo iki kez koşturulur:
    Twin          : tesis = nominal model (tasarımcının elindeki model)
    Gerçek robot  : tesis = params.REAL_ROBOT (modellenmemiş etkiler içerir)

Soru: Twin üzerinde verilen tasarım kararları (hangi kontrolcü daha iyi?) gerçek
robotta da geçerli mi? → metrik farkları ve kontrolcü sıralamalarının uyumu
(Spearman sıra korelasyonu).

    python simulation/run_integrated.py              # tüm kontrolcüler (MPC dahil, ~3–4 dk)
    python simulation/run_integrated.py -c pid lqr   # seçili kontrolcüler
"""

from __future__ import annotations

import argparse
import csv
import sys
from pathlib import Path

import numpy as np
from scipy.stats import spearmanr

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from sbr.controllers import CONTROLLERS  # noqa: E402
from sbr.estimation import KalmanFilter  # noqa: E402
from sbr.metrics import compute_metrics  # noqa: E402
from sbr.params import REAL_ROBOT, RobotParams  # noqa: E402
from sbr.plotting import plot_comparison  # noqa: E402
from sbr.scenarios import SCENARIOS, make_scenario  # noqa: E402
from sbr.sensors import SensorSuite  # noqa: E402
from sbr.simulator import SimConfig, simulate  # noqa: E402

P = RobotParams()
CFG = SimConfig()
DT = CFG.ctrl_dt
BASE_DELAY = 0.005  # IMU/enkoder okuma + iletişim gecikmesi [s]
PLANTS = {"Twin": P, "Gerçek": REAL_ROBOT}
KEYS = ["fallen", "theta_max_deg", "x_err_rms_m", "energy_J", "saturation_pct", "compute_mean_us"]


def run(ctrl_name: str, sc_name: str, plant: RobotParams):
    sc = make_scenario(sc_name, base=plant)
    if sc.sensor_delay == 0.0:
        sc.sensor_delay = BASE_DELAY
    est = KalmanFilter(P, DT, delay_comp=sc.sensor_delay, acc_model="tilt")
    # Gerçekçi algılamada RLS yanlıdır (errors-in-variables) → adaptif kontrolcü
    # temkinli modda: yalnızca kalıcı bir değişim algılanırsa kazanç değiştirir.
    kw = {"event_triggered": True} if ctrl_name == "adaptif" else {}
    return simulate(CONTROLLERS[ctrl_name](P, DT, **kw), sc, CFG, estimator=est, sensors=SensorSuite())


def fmt(v):
    if isinstance(v, str):
        return v
    if isinstance(v, bool):
        return "EVET" if v else "hayır"
    return "—" if v != v else f"{v:.3f}"


def main(argv=None) -> int:
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser()
    ap.add_argument("-c", "--controllers", nargs="+", default=list(CONTROLLERS))
    ap.add_argument("-s", "--scenarios", nargs="+", default=list(SCENARIOS))
    args = ap.parse_args(argv)
    out = ROOT / "results"
    out.mkdir(exist_ok=True)

    M: dict = {}  # (plant, sc, ctrl) -> metrics
    for sc_name in args.scenarios:
        real_results = []
        for c in args.controllers:
            for pl_name, plant in PLANTS.items():
                res = run(c, sc_name, plant)
                M[(pl_name, sc_name, res.controller)] = compute_metrics(res)
                if pl_name == "Gerçek":
                    real_results.append(res)
            m_t, m_r = M[("Twin", sc_name, res.controller)], M[("Gerçek", sc_name, res.controller)]
            print(f"{sc_name} {res.controller:8s} twin: düştü={fmt(m_t['fallen'])} xRMS={m_t['x_err_rms_m']:.3f} "
                  f"| gerçek: düştü={fmt(m_r['fallen'])} xRMS={m_r['x_err_rms_m']:.3f} θmax={m_r['theta_max_deg']:.1f}")
        sc = make_scenario(sc_name)
        plot_comparison(real_results, f"Gerçek robot, tam zincir (sensör + KF + kontrolcü) — {sc.name}: {sc.description}",
                        out / f"entegre_{sc_name}_gercek.png")

    ctrls = list(dict.fromkeys(k[2] for k in M))
    rows = []
    for (pl, sc, c), m in M.items():
        rows.append({"tesis": pl, "senaryo": sc, "kontrolcü": c, **{k: m[k] for k in KEYS}})
    with open(out / "integrated_metrics.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)

    # Twin'in tasarım kararlarını doğru öngörme başarısı
    agree_rows = []
    fall_ok, fall_n = 0, 0
    for sc in args.scenarios:
        for metric in ("x_err_rms_m", "theta_max_deg", "energy_J"):
            tw = [M[("Twin", sc, c)][metric] for c in ctrls]
            re = [M[("Gerçek", sc, c)][metric] for c in ctrls]
            rho = spearmanr(tw, re).statistic if len(ctrls) > 2 else float("nan")
            best_t = ctrls[int(np.argmin(tw))]
            best_r = ctrls[int(np.argmin(re))]
            agree_rows.append((sc, metric, rho, best_t, best_r))
        for c in ctrls:
            fall_n += 1
            fall_ok += M[("Twin", sc, c)]["fallen"] == M[("Gerçek", sc, c)]["fallen"]

    with open(out / "integrated_metrics.md", "w", encoding="utf-8") as f:
        f.write("# İP7 — Entegre sistem: Twin öngörüsü vs gerçek robot\n\n")
        f.write(f"Zincir: sensörler ({BASE_DELAY * 1e3:g} ms gecikme; D6'da 10 ms) → KF-tilt + gecikme telafisi → "
                "kontrolcü. Twin = nominal model; Gerçek = `REAL_ROBOT` (kütle +%10, KM +1 cm, sürtünmeler, "
                "Coulomb 0.15 N, 12 ms motor gecikmesi). Kontrolcüler ve kestirimci yalnızca nominal modeli bilir.\n\n")
        f.write("## Metrikler (Twin → Gerçek)\n\n")
        f.write("| Senaryo | Kontrolcü | Düştü mü | θ maks [°] | Konum RMS [m] | Enerji [J] | Doygunluk [%] | Hesaplama [µs] |\n")
        f.write("|---|---|---|---|---|---|---|---|\n")
        for sc in args.scenarios:
            for c in ctrls:
                a, b = M[("Twin", sc, c)], M[("Gerçek", sc, c)]
                f.write(f"| {sc} | {c} | " + " | ".join(f"{fmt(a[k])} → {fmt(b[k])}" for k in KEYS) + " |\n")
        f.write("\n## Twin tasarım kararlarını doğru öngörüyor mu?\n\n")
        f.write(f"- Düşme/ayakta kalma öngörüsü doğruluğu: **{fall_ok}/{fall_n}**\n\n")
        f.write("| Senaryo | Metrik | Spearman ρ (twin vs gerçek sıralama) | Twin'e göre en iyi | Gerçekte en iyi |\n|---|---|---|---|---|\n")
        for sc, metric, rho, bt, br in agree_rows:
            f.write(f"| {sc} | {metric} | {rho:.2f} | {bt} | {br}{'' if bt == br else ' ⚠'} |\n")
        rhos = np.array([r[2] for r in agree_rows], float)
        same = sum(r[3] == r[4] for r in agree_rows)
        f.write(f"\nOrtalama ρ = **{np.nanmean(rhos):.2f}**; en iyi kontrolcü {same}/{len(agree_rows)} durumda aynı.\n")
    print(f"→ {out / 'integrated_metrics.md'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
