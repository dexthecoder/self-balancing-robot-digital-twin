"""Tüm deneyleri sırayla çalıştırır ve results/ klasörünü baştan üretir.

    python simulation/run_all.py          # ~10–15 dk (MPC çözümleri en uzun kısım)
    python simulation/run_all.py --quick  # MPC'siz hızlı tur

Sıra: İP4 karşılaştırma → parametre taramaları → İP3 kestirim → İP5 adaptif →
      İP6 Digital Twin → İP7 entegre sistem → animasyonlar
"""

from __future__ import annotations

import argparse
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--quick", action="store_true", help="MPC'yi atla")
    args = ap.parse_args()
    ctrls = ["pid", "lqr", "lqi", "adaptif"] + ([] if args.quick else ["mpc"])
    steps = [
        ["run_experiments.py", "-c", *ctrls],
        ["sweep.py", "all", "-c", *ctrls],
        ["run_estimation.py"],
        ["run_adaptive.py"],
        ["run_digital_twin.py"],
        ["run_integrated.py", "-c", *ctrls],
        ["animate.py", "-s", "D3", "D4"],
    ]
    t_all = time.time()
    for step in steps:
        t0 = time.time()
        print(f"\n=== {' '.join(step)} ===", flush=True)
        r = subprocess.run([sys.executable, str(HERE / step[0]), *step[1:]])
        if r.returncode != 0:
            print(f"HATA: {step[0]} (kod {r.returncode})")
            return r.returncode
        print(f"--- {time.time() - t0:.0f} s", flush=True)
    print(f"\nTamamlandı: {time.time() - t_all:.0f} s")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
