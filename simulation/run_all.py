"""Tüm senaryoları ve parametre taramalarını çalıştırır → results/ip2/ (grafikler, ozet.csv).

Kullanım: python simulation/run_all.py [--animate] [--only D3 D6]
"""

from __future__ import annotations

import argparse
import csv
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

import matplotlib  # noqa: E402

matplotlib.use("Agg")

from sbr.model import DEFAULT_PARAMS  # noqa: E402
from sbr.sim import SWEEPS, BaselineLQR, ZeroController, make_scenario, simulate  # noqa: E402
from sbr.sim.visualize import animate, plot_result, plot_sweep  # noqa: E402

OUT = ROOT / "results" / "ip2"
ANIMATED = ("D2", "D3", "D5")


def run(name: str, **kw):
    ctrl = ZeroController() if name == "ACIK" else BaselineLQR(DEFAULT_PARAMS)
    return simulate(make_scenario(name, **kw), ctrl)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("--animate", action="store_true")
    ap.add_argument("--only", nargs="*", default=None)
    args = ap.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    names = args.only or ["ACIK", "D1", "D2", "D3", "D4", "D5", "D6"]
    rows = []

    for name in names:
        res = run(name)
        m = res.metrics()
        m["kosu"] = "varsayilan"
        rows.append(m)
        plot_result(res, OUT / f"{res.scenario.name}.png")
        status = "DÜŞTÜ" if res.fell else "dengede"
        print(f"{res.scenario.name:28s} {status:8s} max eğim {m['egim_max_deg']:6.2f}°  "
              f"enerji {m['enerji_elek_J']:6.2f} J  ({res.wall_time:.1f} s)")
        if args.animate and name in ANIMATED:
            animate(res, OUT / f"{res.scenario.name}.gif", fps=15)

        if name in SWEEPS:
            param, values = SWEEPS[name]
            sweep = []
            for v in values:
                r = run(name, **{param: v})
                mm = r.metrics()
                mm["kosu"] = f"tarama:{param}={v}"
                rows.append(mm)
                sweep.append(r)
                print(f"    {param}={v!s:6s} {'DÜŞTÜ' if r.fell else 'dengede':8s} "
                      f"max eğim {mm['egim_max_deg']:6.2f}°  yerleşme {mm['yerlesme_s']:.2f} s")
            tag_key = next(iter(sweep[0].scenario.tags))
            plot_sweep(sweep, tag_key, OUT / f"tarama_{name}.png")

    keys: list[str] = []
    for r in rows:
        keys += [k for k in r if k not in keys]
    with open(OUT / "ozet.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=["kosu"] + [k for k in keys if k != "kosu"])
        w.writeheader()
        for r in rows:
            w.writerow({k: (f"{v:.5g}" if isinstance(v, float) else v) for k, v in r.items()})
    print(f"\nÖzet: {OUT / 'ozet.csv'}")


if __name__ == "__main__":
    main()
