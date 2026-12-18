"""İP2 — Simülasyon sonuçlarının grafikleri ve animasyonu."""

from __future__ import annotations

from pathlib import Path
from typing import Sequence

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.animation import FuncAnimation, PillowWriter
from matplotlib.patches import Circle, Polygon

from ..model.dynamics import PSI, PSID, S, SD, TH, X, Y
from .simulator import SimResult

DEG = 180.0 / np.pi


def _mark_events(ax, res: SimResult) -> None:
    for t, _ in res.events:
        ax.axvline(t, color="0.6", lw=0.8, ls=":")


def plot_result(res: SimResult, path: str | Path | None = None, show: bool = False):
    """Tek bir simülasyonun 6 panelli özeti."""
    d, t = res.data, res.t
    x, ref = d["x"], d["ref"]
    fig, axs = plt.subplots(3, 2, figsize=(12, 9), sharex=True)
    title = f"{res.scenario.name} — {res.controller}"
    if res.fell:
        title += f"  (DÜŞTÜ, t={res.fall_time:.2f} s)"
    fig.suptitle(title, fontsize=12, fontweight="bold")

    ax = axs[0, 0]
    ax.plot(t, x[:, TH] * DEG, label="θ (zemin normaline göre)")
    ax.plot(t, d["theta_eq"] * DEG, "--", label="θ* (denge)")
    ax.plot(t, (x[:, TH] - d["alpha"]) * DEG, alpha=0.6, lw=0.9, label="θ − α (düşeye göre)")
    ax.set_ylabel("eğim [°]")
    ax.legend(fontsize=8, loc="best")

    ax = axs[0, 1]
    ax.plot(t, x[:, S], label="s")
    ax.plot(t, ref[:, 0], "--", label="s_ref")
    ax2 = ax.twinx()
    ax2.plot(t, x[:, SD], color="C2", alpha=0.7, label="ṡ")
    ax2.plot(t, ref[:, 1], "--", color="C3", alpha=0.7, label="v_ref")
    ax.set_ylabel("konum [m]")
    ax2.set_ylabel("hız [m/s]")
    h1, l1 = ax.get_legend_handles_labels()
    h2, l2 = ax2.get_legend_handles_labels()
    ax.legend(h1 + h2, l1 + l2, fontsize=8, loc="best")

    ax = axs[1, 0]
    ax.plot(t, d["cmd"][:, 0], lw=0.8, alpha=0.6, label="komut R")
    ax.plot(t, d["tau"][:, 0], label="uygulanan R")
    ax.plot(t, d["tau"][:, 1], label="uygulanan L")
    lim = res.scenario.params.motor.torque_max
    ax.axhline(lim, color="k", lw=0.6, ls="--")
    ax.axhline(-lim, color="k", lw=0.6, ls="--")
    ax.set_ylabel("tork [N·m]")
    ax.legend(fontsize=8, loc="best")

    ax = axs[1, 1]
    ax.plot(t, x[:, PSI] * DEG, label="ψ")
    ax.plot(t, ref[:, 2] * DEG, "--", label="ψ_ref")
    ax.plot(t, x[:, PSID] * DEG, alpha=0.6, label="ψ̇ [°/s]")
    ax.set_ylabel("sapma [°]")
    ax.legend(fontsize=8, loc="best")

    ax = axs[2, 0]
    ax.plot(t, d["push"], label="itme [N]")
    ax.plot(t, d["alpha"] * DEG, label="zemin eğimi α [°]")
    ax.plot(t, d["m_b"] - d["m_b"][0], label="ek yük [kg]")
    ax.set_ylabel("bozucular")
    ax.set_xlabel("t [s]")
    ax.legend(fontsize=8, loc="best")

    ax = axs[2, 1]
    ax.plot(t, d["E_elec"], label="elektrik enerjisi [J]")
    ax.plot(t, d["E_mech"], label="∫τ·ω dt [J]")
    ax2 = ax.twinx()
    ax2.plot(t, d["friction_ratio"], color="C3", alpha=0.6, label="|F_t|/(μN)")
    ax2.axhline(1.0, color="C3", lw=0.6, ls="--")
    ax2.set_ylabel("sürtünme kullanım oranı")
    ax.set_xlabel("t [s]")
    h1, l1 = ax.get_legend_handles_labels()
    h2, l2 = ax2.get_legend_handles_labels()
    ax.legend(h1 + h2, l1 + l2, fontsize=8, loc="best")

    for a in axs.flat:
        a.grid(alpha=0.3)
        _mark_events(a, res)
    fig.tight_layout()
    if path:
        fig.savefig(path, dpi=120)
    if show:
        plt.show()
    else:
        plt.close(fig)
    return fig


def plot_sweep(results: Sequence[SimResult], param: str, path: str | Path | None = None,
               show: bool = False):
    """Bir parametre taramasında eğim, konum ve torkun üst üste çizimi."""
    fig, axs = plt.subplots(3, 1, figsize=(10, 9), sharex=True)
    cmap = plt.get_cmap("viridis")
    n = len(results)
    for i, r in enumerate(results):
        c = cmap(i / max(1, n - 1))
        val = r.scenario.tags.get(param, "?")
        lab = f"{param}={val}" + (" (düştü)" if r.fell else "")
        x = r["x"]
        axs[0].plot(r.t, (x[:, TH] - r["theta_eq"]) * DEG, color=c, label=lab)
        axs[1].plot(r.t, x[:, S] - r["ref"][:, 0], color=c)
        axs[2].plot(r.t, r["tau"].sum(axis=1), color=c)
    axs[0].set_ylabel("θ − θ* [°]")
    axs[1].set_ylabel("konum hatası [m]")
    axs[2].set_ylabel("τ_R + τ_L [N·m]")
    axs[2].set_xlabel("t [s]")
    axs[0].legend(fontsize=8, ncol=2)
    axs[0].set_title(f"{results[0].scenario.name}: {param} taraması")
    for a in axs:
        a.grid(alpha=0.3)
    fig.tight_layout()
    if path:
        fig.savefig(path, dpi=120)
    if show:
        plt.show()
    else:
        plt.close(fig)
    return fig


def animate(res: SimResult, path: str | Path | None = None, fps: int = 25,
            speed: float = 1.0, show: bool = False):
    """Yandan görünüm (eğimli zemin ile) + üstten yörünge animasyonu (GIF)."""
    p = res.scenario.params
    d, t = res.data, res.t
    x = d["x"]
    alpha = d["alpha"]
    # Yandan görünüm: yol boyunca zemin profili (s ekseni → dünya koordinatı)
    ds = np.diff(x[:, S], prepend=x[0, S])
    gx = np.cumsum(ds * np.cos(alpha))
    gz = np.cumsum(ds * np.sin(alpha))
    body_h = 2.2 * p.l

    step = max(1, int(round(speed / (fps * res.scenario.dt_control))))
    frames = range(0, len(t), step)

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12, 4.8),
                                   gridspec_kw={"width_ratios": [1.6, 1]})
    # Robotu izleyen kamera: sabit genişlikte pencere
    win_w = max(1.0, 6 * body_h)
    win_h = 0.55 * win_w
    ax1.set_aspect("equal", adjustable="box")
    ax1.set_title("Yandan görünüm (kamera robotu izler)")
    ax1.grid(alpha=0.3)
    # Zemin çizgisi (gidilen yolun ötesine düz uzatılmış)
    ax1.plot(np.r_[gx[0] - 3, gx, gx[-1] + 3], np.r_[gz[0], gz, gz[-1]], color="0.3", lw=2)

    wheel = Circle((0, 0), p.r, fc="0.25", ec="k", zorder=3)
    ax1.add_patch(wheel)
    spoke, = ax1.plot([], [], color="w", lw=1.5, zorder=4)
    body = Polygon(np.zeros((4, 2)), closed=True, fc="tab:blue", ec="k", alpha=0.85)
    ax1.add_patch(body)
    arrow = ax1.annotate("", xy=(0, 0), xytext=(0, 0),
                         arrowprops=dict(arrowstyle="->", color="red", lw=2))
    txt = ax1.text(0.02, 0.95, "", transform=ax1.transAxes, va="top", fontsize=9,
                   family="monospace")

    ax2.plot(x[:, X], x[:, Y], color="0.7", lw=1)
    pos, = ax2.plot([], [], "o", color="tab:blue")
    head, = ax2.plot([], [], color="tab:red", lw=2)
    half = 0.5 * max(np.ptp(x[:, X]), np.ptp(x[:, Y])) + 0.3
    cx, cy = 0.5 * (x[:, X].min() + x[:, X].max()), 0.5 * (x[:, Y].min() + x[:, Y].max())
    ax2.set_xlim(cx - half, cx + half)
    ax2.set_ylim(cy - half, cy + half)
    ax2.set_aspect("equal", adjustable="box")
    ax2.set_title("Üstten görünüm (X–Y)")
    ax2.grid(alpha=0.3)
    fig.suptitle(f"{res.scenario.name} — {res.controller}", fontweight="bold")

    def draw(k: int):
        a = alpha[k]
        n_vec = np.array([-np.sin(a), np.cos(a)])         # zemin normali
        c = np.array([gx[k], gz[k]]) + p.r * n_vec        # aks merkezi
        wheel.center = c
        ax1.set_xlim(c[0] - 0.5 * win_w, c[0] + 0.5 * win_w)
        ax1.set_ylim(c[1] - 0.3 * win_h, c[1] + 0.7 * win_h)
        phi = x[k, S] / p.r
        spoke.set_data([c[0], c[0] + p.r * np.sin(phi - a)], [c[1], c[1] + p.r * np.cos(phi - a)])
        lean = x[k, TH] - a                                # düşeye göre
        up = np.array([np.sin(lean), np.cos(lean)])
        side = np.array([np.cos(lean), -np.sin(lean)])
        w = 0.35 * p.l
        body.set_xy([c - side * w, c + side * w, c + side * w + up * body_h,
                     c - side * w + up * body_h])
        F = d["push"][k]
        if F != 0:
            tip = c + up * min(body_h, 0.2)
            arrow.xy = tip
            arrow.set_position(tip - np.array([np.sign(F) * 0.15, 0]))
            arrow.set_visible(True)
        else:
            arrow.set_visible(False)
        txt.set_text(f"t={t[k]:5.2f} s  θ−α={np.degrees(lean):+6.1f}°  v={x[k, SD]:+.2f} m/s")
        pos.set_data([x[k, X]], [x[k, Y]])
        hl = 0.15
        head.set_data([x[k, X], x[k, X] + hl * np.cos(x[k, PSI])],
                      [x[k, Y], x[k, Y] + hl * np.sin(x[k, PSI])])
        return wheel, spoke, body, arrow, txt, pos, head

    anim = FuncAnimation(fig, draw, frames=frames, interval=1000 / fps, blit=False)
    if path:
        anim.save(path, writer=PillowWriter(fps=fps))
    if show:
        plt.show()
    else:
        plt.close(fig)
    return anim
