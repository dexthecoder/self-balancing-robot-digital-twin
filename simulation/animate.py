"""Çalışan simülasyonun animasyonu (GIF).

    python simulation/animate.py                  # varsayılan: D3 ve D4 (gerçek robot, tam zincir)
    python simulation/animate.py -s D5 -c lqi
    python simulation/animate.py -s D2 --ideal    # nominal tesis, ideal ölçüm

Çıktı: results/animasyon_<senaryo>_<kontrolcü>.gif
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

import matplotlib  # noqa: E402

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.animation import FuncAnimation, PillowWriter  # noqa: E402
from matplotlib.patches import Circle, FancyArrow, Polygon  # noqa: E402

from sbr.controllers import CONTROLLERS  # noqa: E402
from sbr.estimation import KalmanFilter  # noqa: E402
from sbr.params import REAL_ROBOT, RobotParams  # noqa: E402
from sbr.plotting import AXIS, MUTED, SERIES, SURFACE, TEXT, TEXT_2, apply_theme  # noqa: E402
from sbr.scenarios import make_scenario  # noqa: E402
from sbr.sensors import SensorSuite  # noqa: E402
from sbr.simulator import SimConfig, simulate  # noqa: E402

P = RobotParams()


def ground_height(x: np.ndarray, sc) -> np.ndarray:
    """Konuma bağlı eğimden zemin yüksekliği (görselleştirme için integral)."""
    xs = np.asarray(x, float)
    xg = np.linspace(min(xs.min(), -2), max(xs.max(), 4), 3000)
    a = np.array([sc.slope(0.0, xi) for xi in xg])
    zg = np.concatenate([[0], np.cumsum(np.tan(a[1:]) * np.diff(xg))])
    zg -= np.interp(0.0, xg, zg)
    return np.interp(xs, xg, zg)


def animate(sc_name: str, ctrl: str, ideal: bool, out: Path, fps: int = 25) -> Path:
    plant = P if ideal else REAL_ROBOT
    sc = make_scenario(sc_name, base=plant)
    cfg = SimConfig()
    if ideal:
        res = simulate(CONTROLLERS[ctrl](P, cfg.ctrl_dt), sc, cfg)
    else:
        if sc.sensor_delay == 0.0:
            sc.sensor_delay = 0.005
        est = KalmanFilter(P, cfg.ctrl_dt, delay_comp=sc.sensor_delay, acc_model="tilt")
        res = simulate(CONTROLLERS[ctrl](P, cfg.ctrl_dt), sc, cfg, estimator=est, sensors=SensorSuite())

    step = max(1, int(round(1.0 / (fps * cfg.dt))))
    idx = np.arange(0, len(res.t), step)
    x, th = res.s[:, 0], res.s[:, 1]
    r = plant.r
    body_h = 0.24
    body_w = 0.07

    apply_theme()
    fig, (ax, axp) = plt.subplots(2, 1, figsize=(7, 5.2), gridspec_kw=dict(height_ratios=[3, 1.2]))
    ax.set_aspect("equal")
    ax.grid(False)
    ax.set_yticks([])
    ax.set_xlabel("x [m]")
    title = f"{sc.name}: {sc.description}\n{res.controller}" + (" — ideal ölçüm" if ideal else " — gerçek robot, tam zincir")
    fig.suptitle(title, color=TEXT, fontsize=9.5, fontweight="bold", x=0.02, ha="left")

    xg = np.linspace(x.min() - 1.5, x.max() + 1.5, 600)
    zg = ground_height(xg, sc)
    ax.fill_between(xg, zg - 0.2, zg, color=GRID_FILL, zorder=0)
    ax.plot(xg, zg, color=AXIS, linewidth=1.5, zorder=1)

    wheel = Circle((0, r), r, facecolor=SURFACE, edgecolor=TEXT_2, linewidth=1.5, zorder=3)
    spoke, = ax.plot([], [], color=TEXT_2, linewidth=1.2, zorder=4)
    body = Polygon(np.zeros((4, 2)), closed=True, facecolor=SERIES[0], edgecolor=TEXT, linewidth=0.8, alpha=0.9, zorder=2)
    payload = Polygon(np.zeros((4, 2)), closed=True, facecolor=SERIES[3], edgecolor=TEXT, linewidth=0.8, zorder=2.5, visible=False)
    ref_mark, = ax.plot([], [], marker="v", color=SERIES[1], markersize=9, linestyle="none", zorder=5)
    ax.add_patch(wheel)
    ax.add_patch(body)
    ax.add_patch(payload)
    arrow_holder = {"a": None}
    info = ax.text(0.01, 0.97, "", transform=ax.transAxes, va="top", fontsize=8.5, color=TEXT, family="monospace")
    ax.text(0.99, 0.97, "▼ referans konum", transform=ax.transAxes, va="top", ha="right", fontsize=8, color=SERIES[1])

    # Alt panel: θ(t)
    axp.plot(res.t, np.degrees(th), color=SERIES[0], linewidth=1.4)
    axp.axhline(0, color=AXIS, linewidth=0.8)
    axp.set_ylabel("θ [°]")
    axp.set_xlabel("Zaman [s]")
    axp.set_xlim(0, res.t[-1])
    cursor = axp.axvline(0, color=SERIES[1], linewidth=1.2)

    payload_on = None
    if sc.name == "D4":
        base_M = plant.M
        payload_on = np.array([sc.plant(t).M > base_M + 1e-9 for t in res.t])

    def rot(pts, ang, origin):
        c, s = np.cos(ang), np.sin(ang)
        R = np.array([[c, s], [-s, c]])  # θ > 0: +x yönüne eğik (saat yönü)
        return pts @ R.T + origin

    def frame(k):
        i = idx[k]
        xi, ti = x[i], th[i]
        zi = float(ground_height(np.array([xi]), sc)[0])
        center = np.array([xi, zi + r])
        wheel.center = center
        phi = xi / r
        spoke.set_data([center[0], center[0] + r * np.sin(phi)], [center[1], center[1] + r * np.cos(phi)])
        local = np.array([[-body_w / 2, 0], [body_w / 2, 0], [body_w / 2, body_h], [-body_w / 2, body_h]])
        body.set_xy(rot(local, ti, center))
        if payload_on is not None:
            payload.set_visible(bool(payload_on[i]))
            pl = np.array([[-0.05, body_h], [0.05, body_h], [0.05, body_h + 0.06], [-0.05, body_h + 0.06]])
            payload.set_xy(rot(pl, ti, center))
        ref_mark.set_data([res.x_ref[i]], [float(ground_height(np.array([res.x_ref[i]]), sc)[0]) + 0.36])
        if arrow_holder["a"] is not None:
            arrow_holder["a"].remove()
            arrow_holder["a"] = None
        if abs(res.F_d[i]) > 0:
            com = rot(np.array([[0, plant.l]]), ti, center)[0]
            L = 0.15 * np.sign(res.F_d[i])
            arrow_holder["a"] = FancyArrow(com[0] - L - 0.02 * np.sign(L), com[1], L, 0, width=0.012,
                                           head_width=0.04, head_length=0.03, color=SERIES[7], zorder=6)
            ax.add_patch(arrow_holder["a"])
        ax.set_xlim(xi - 0.6, xi + 0.6)
        ax.set_ylim(zi - 0.08, zi + 0.45)
        info.set_text(f"t = {res.t[i]:4.2f} s   θ = {np.degrees(ti):+6.1f}°   x = {xi:+.3f} m   τ = {res.tau[i]:+.2f} N·m"
                      + ("   DÜŞTÜ" if res.fallen and i == len(res.t) - 1 else ""))
        cursor.set_xdata([res.t[i], res.t[i]])
        return []

    fig.tight_layout()
    anim = FuncAnimation(fig, frame, frames=len(idx), interval=1000 / fps, blit=False)
    path = out / f"animasyon_{sc_name}_{ctrl}{'_ideal' if ideal else ''}.gif"
    anim.save(path, writer=PillowWriter(fps=fps), dpi=80)
    plt.close(fig)
    return path


GRID_FILL = "#ecebe6"


def main(argv=None) -> int:
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser()
    ap.add_argument("-s", "--scenarios", nargs="+", default=["D3", "D4"])
    ap.add_argument("-c", "--controller", default=None, help="varsayılan: D4 için adaptif, diğerleri için lqi")
    ap.add_argument("--ideal", action="store_true")
    args = ap.parse_args(argv)
    out = ROOT / "results"
    out.mkdir(exist_ok=True)
    for sc in args.scenarios:
        c = args.controller or ("adaptif" if sc.upper() == "D4" else "lqi")
        p = animate(sc.upper(), c, args.ideal, out)
        print(f"→ {p} ({p.stat().st_size / 1e6:.1f} MB)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
