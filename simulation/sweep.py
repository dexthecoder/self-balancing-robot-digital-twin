"""Parametre taramaları: kontrolcülerin hangi koşulda başarısız olduğunu gösterir.

    python simulation/sweep.py delay    # algılama gecikmesi 0–40 ms (D6, gürültüsüz)
    python simulation/sweep.py push     # itme kuvveti 2–20 N (D3)
    python simulation/sweep.py payload  # yük kütlesi 0–1.6 kg, 0.25 m yükseklikte (D4)

Çıktılar results/sweep_<ad>.png ve results/sweep_<ad>.csv.
"""

from __future__ import annotations

import argparse
import csv
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from sbr.controllers import CONTROLLERS  # noqa: E402
from sbr.metrics import compute_metrics  # noqa: E402
from sbr.params import RobotParams  # noqa: E402
from sbr.plotting import plot_sweep  # noqa: E402
from sbr.scenarios import make_scenario  # noqa: E402
from sbr.simulator import SimConfig, simulate  # noqa: E402


def late_theta_p2p(res, window: float = 1.5) -> float:
    """Son `window` saniyedeki θ tepe-tepe genliği [°]: kalıcı salınımın ölçüsü."""
    if res.fallen:
        return float("nan")
    th = np.degrees(res.s[res.t > res.t[-1] - window, 1])
    return float(np.ptp(th))


SWEEPS = {
    "delay": dict(
        scenario="D6",
        param="delay_ms",
        values=np.arange(0, 42.5, 2.5),
        # Uzun koşu: son 1.5 s'lik pencere itme sonrası geçici rejimin dışında kalsın
        fixed=dict(noise_scale=0.0, t_end=8.0),
        metric=late_theta_p2p,
        xlabel="Algılama gecikmesi [ms]",
        ylabel="Son 1.5 s θ tepe-tepe [°]",
        title="Gecikme taraması — kalıcı salınım genliği (× = düştü)",
        threshold=1.0,
        threshold_label="1° kabul sınırı",
    ),
    "push": dict(
        scenario="D3",
        param="push_N",
        values=np.arange(2, 22, 2.0),
        fixed={},
        metric=lambda r: compute_metrics(r)["theta_max_deg"],
        xlabel="İtme kuvveti [N] (100 ms)",
        ylabel="θ maks (mutlak) [°]",
        title="İtme taraması — en büyük eğim (× = düştü)",
        threshold=None,
        threshold_label="",
    ),
    "payload": dict(
        scenario="D4",
        param="payload_kg",
        values=np.arange(0, 1.7, 0.2),
        fixed=dict(payload_h=0.25),
        metric=lambda r: compute_metrics(r)["x_err_rms_m"],
        xlabel="Eklenen yük [kg] (0.25 m yükseklikte)",
        ylabel="Konum hatası RMS [m]",
        title="Yük taraması — model uyumsuzluğunun takip hatasına etkisi (× = düştü)",
        threshold=None,
        threshold_label="",
    ),
}


def main(argv=None) -> int:
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("sweep", choices=list(SWEEPS) + ["all"])
    ap.add_argument("-c", "--controllers", nargs="+", default=list(CONTROLLERS))
    ap.add_argument("-o", "--out", default=str(ROOT / "results"))
    args = ap.parse_args(argv)

    names = list(SWEEPS) if args.sweep == "all" else [args.sweep]
    nominal = RobotParams()
    cfg = SimConfig()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)

    for name in names:
        sw = SWEEPS[name]
        vals = sw["values"]
        series, fallen = {}, {}
        rows = []
        for c_name in args.controllers:
            ys, fs = [], []
            label = None
            for v in vals:
                sc = make_scenario(sw["scenario"], **{sw["param"]: float(v)}, **sw["fixed"])
                res = simulate(CONTROLLERS[c_name](nominal, cfg.ctrl_dt), sc, cfg)
                label = res.controller
                y = sw["metric"](res)
                ys.append(y)
                fs.append(res.fallen)
                rows.append({"controller": label, sw["param"]: float(v), "metric": y, "fallen": res.fallen})
            ys = np.array(ys, dtype=float)
            fs = np.array(fs)
            # Düşülen noktaları grafikte görünür kılmak için eksenin üstüne yerleştir
            finite = ys[np.isfinite(ys)]
            top = (np.max(finite) if finite.size else 1.0) * 1.1
            ys = np.where(fs | ~np.isfinite(ys), top, ys)
            series[label], fallen[label] = ys, fs
            first_fail = vals[fs][0] if fs.any() else None
            print(f"{name:8s} {label:4s} ilk düşme: {first_fail}")
        path = plot_sweep(vals, series, fallen, sw["xlabel"], sw["ylabel"], sw["title"],
                          out / f"sweep_{name}.png", sw["threshold"], sw["threshold_label"])
        with open(out / f"sweep_{name}.csv", "w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)
        print(f"  → {path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
