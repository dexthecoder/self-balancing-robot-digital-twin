"""Tek senaryoyu çalıştırır; metrik, grafik ve isteğe bağlı GIF/CSV üretir.

Örnek: python simulation/run_scenario.py D3 --set force=12 --animate
Senaryolar: D1–D6, ACIK. Parametreleri görmek için: --list
"""

from __future__ import annotations

import argparse
import inspect
import sys
from dataclasses import replace
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

import matplotlib  # noqa: E402

from sbr.sim import SCENARIOS, BaselineLQR, ZeroController, make_scenario, simulate  # noqa: E402


def _parse_value(v: str):
    for cast in (int, float):
        try:
            return cast(v)
        except ValueError:
            pass
    return v


def _kv(items: list[str]) -> dict:
    out = {}
    for it in items or []:
        if "=" not in it:
            raise SystemExit(f"'{it}' anahtar=değer biçiminde olmalı")
        k, v = it.split("=", 1)
        out[k.strip()] = _parse_value(v.strip())
    return out


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("scenario", help="D1..D6 ya da ACIK")
    ap.add_argument("--set", action="append", metavar="PARAM=DEĞER",
                    help="senaryo parametresi (ör. force=20)")
    ap.add_argument("--robot", action="append", metavar="PARAM=DEĞER",
                    help="gerçek robotun fiziksel parametresi (kontrolcü nominal kalır)")
    ap.add_argument("--controller", choices=["lqr", "none"], default=None)
    ap.add_argument("--seed", type=int, default=None)
    ap.add_argument("--out", default=str(ROOT / "results" / "ip2"), help="çıktı klasörü")
    ap.add_argument("--animate", action="store_true", help="GIF animasyonu kaydet")
    ap.add_argument("--csv", action="store_true", help="zaman serisini CSV olarak kaydet")
    ap.add_argument("--show", action="store_true", help="grafikleri ekranda aç")
    ap.add_argument("--list", action="store_true", help="senaryonun parametrelerini listele")
    args = ap.parse_args()

    if not args.show:
        matplotlib.use("Agg")
    from sbr.sim.visualize import animate, plot_result

    key = args.scenario.upper()
    if args.list:
        sig = inspect.signature(SCENARIOS[key])
        print(f"{key} parametreleri:")
        for name, prm in sig.parameters.items():
            print(f"  {name} = {prm.default!r}")
        return

    sc = make_scenario(key, **_kv(args.set))
    if args.robot:
        sc = replace(sc, params=replace(sc.params, **_kv(args.robot)))
    if args.seed is not None:
        sc = replace(sc, seed=args.seed)
    ctrl_name = args.controller or ("none" if key == "ACIK" else "lqr")
    from sbr.model import DEFAULT_PARAMS

    # Kontrolcü her zaman NOMİNAL parametrelerle tasarlanır (model uyumsuzluğu)
    ctrl = ZeroController() if ctrl_name == "none" else BaselineLQR(DEFAULT_PARAMS)

    print(f"▶ {sc.name}: {sc.description}")
    res = simulate(sc, ctrl)
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    stem = sc.name + "".join(f"_{k}{v}" for k, v in _kv(args.set).items())

    print("\nMetrikler:")
    for k, v in res.metrics().items():
        print(f"  {k:22s} {v:.4g}" if isinstance(v, float) else f"  {k:22s} {v}")
    if res.events:
        print("\nOlaylar:")
        for t, lab in sorted(res.events):
            print(f"  t={t:6.2f} s  {lab}")

    plot_result(res, out / f"{stem}.png", show=args.show)
    print(f"\nGrafik: {out / (stem + '.png')}")
    if args.csv:
        res.save_csv(out / f"{stem}.csv")
        print(f"CSV:    {out / (stem + '.csv')}")
    if args.animate:
        animate(res, out / f"{stem}.gif", show=args.show)
        print(f"GIF:    {out / (stem + '.gif')}")


if __name__ == "__main__":
    main()
