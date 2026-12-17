"""D1–D6 senaryolarını seçilen kontrolcülerle çalıştırır; grafik ve metrik tablosu üretir.

Örnekler:
    python simulation/run_experiments.py                      # tüm senaryolar, tüm kontrolcüler
    python simulation/run_experiments.py -s D3 -c pid lqr     # yalnızca D3, PID ve LQR
    python simulation/run_experiments.py -s D3 --param push_N=8

Çıktılar (varsayılan results/):
    <senaryo>_karsilastirma.png   zaman cevabı karşılaştırması
    metrics.csv, metrics.md       tüm koşuların metrikleri
"""

from __future__ import annotations

import argparse
import csv
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))  # paket kurulmadan da çalışsın

from sbr.controllers import CONTROLLERS  # noqa: E402
from sbr.metrics import METRIC_LABELS, compute_metrics  # noqa: E402
from sbr.params import RobotParams  # noqa: E402
from sbr.plotting import plot_comparison  # noqa: E402
from sbr.scenarios import SCENARIOS, make_scenario  # noqa: E402
from sbr.simulator import SimConfig, simulate  # noqa: E402

TABLE_KEYS = [
    "fallen",
    "theta_max_deg",
    "theta_settle_s",
    "x_err_rms_m",
    "x_err_final_m",
    "x_overshoot_m",
    "energy_J",
    "saturation_pct",
    "compute_mean_us",
]


def parse_params(items: list[str]) -> dict:
    out = {}
    for it in items or []:
        k, v = it.split("=", 1)
        out[k] = float(v)
    return out


def fmt(v) -> str:
    if isinstance(v, bool):
        return "EVET" if v else "hayır"
    if v != v:  # NaN
        return "—"
    return f"{v:.3f}"


def main(argv=None) -> int:
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-s", "--scenarios", nargs="+", default=list(SCENARIOS))
    ap.add_argument("-c", "--controllers", nargs="+", default=list(CONTROLLERS))
    ap.add_argument("--param", nargs="*", help="senaryo parametresi, ör. push_N=8")
    ap.add_argument("-o", "--out", default=str(ROOT / "results"))
    ap.add_argument("--seed", type=int, default=0)
    args = ap.parse_args(argv)

    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    nominal = RobotParams()
    cfg = SimConfig(seed=args.seed)
    extra = parse_params(args.param)
    rows = []

    for sc_name in args.scenarios:
        sc = make_scenario(sc_name, **extra)
        results = []
        for c_name in args.controllers:
            ctrl = CONTROLLERS[c_name](nominal, cfg.ctrl_dt)
            res = simulate(ctrl, sc, cfg)
            results.append(res)
            m = compute_metrics(res)
            rows.append({"scenario": sc.name, "description": sc.description, "controller": res.controller, **m})
            print(f"{sc.name} {res.controller:4s} " + "  ".join(f"{k}={fmt(m[k])}" for k in TABLE_KEYS))
        fig = plot_comparison(results, f"{sc.name} — {sc.description}", out / f"{sc.name}_karsilastirma.png")
        print(f"  → {fig.relative_to(ROOT) if fig.is_relative_to(ROOT) else fig}")

    with open(out / "metrics.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)

    with open(out / "metrics.md", "w", encoding="utf-8") as f:
        f.write("# Deney metrikleri\n\n")
        f.write("`python simulation/run_experiments.py` ile üretilmiştir. "
                "Kontrolcüler nominal model ile tasarlanmıştır.\n\n")
        f.write("| Senaryo | Kontrolcü | " + " | ".join(METRIC_LABELS[k] for k in TABLE_KEYS) + " |\n")
        f.write("|---|---|" + "---|" * len(TABLE_KEYS) + "\n")
        for r in rows:
            f.write(f"| {r['scenario']} | {r['controller']} | " + " | ".join(fmt(r[k]) for k in TABLE_KEYS) + " |\n")
        f.write("\n**Senaryolar**\n\n")
        for name in dict.fromkeys(r["scenario"] for r in rows):
            desc = next(r["description"] for r in rows if r["scenario"] == name)
            f.write(f"- **{name}**: {desc}\n")
    print(f"Metrikler: {out / 'metrics.md'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
