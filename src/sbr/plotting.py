"""Sonuç grafikleri (matplotlib, rapor için statik PNG).

Renkler sabit sırayla kontrolcüye atanır (renk varlığa aittir, sıraya değil) ve
her kontrolcünün ayrıca kendi çizgi stili vardır; böylece renk körlüğünde ve
siyah-beyaz baskıda da ayırt edilebilir. Referans her zaman gri kesikli çizgidir.
"""

from __future__ import annotations

from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from .simulator import SimResult  # noqa: E402

SURFACE = "#fcfcfb"
TEXT = "#0b0b0b"
TEXT_2 = "#52514e"
MUTED = "#898781"
GRID = "#e1e0d9"
AXIS = "#c3c2b7"

# Kategorik sıra (doğrulanmış palet): 1 mavi, 2 turuncu, 3 su yeşili, 4 sarı ...
SERIES = ["#2a78d6", "#eb6834", "#1baf7a", "#eda100", "#e87ba4", "#008300", "#6250d6", "#e34948"]
CONTROLLER_STYLE = {
    "PID": dict(color=SERIES[0], linestyle="-"),
    "LQR": dict(color=SERIES[1], linestyle=(0, (6, 2))),
    "LQI": dict(color=SERIES[2], linestyle=(0, (2, 1.5))),
    "MPC": dict(color=SERIES[3], linestyle=(0, (6, 2, 2, 2))),
    "Adaptif": dict(color=SERIES[4], linestyle="-"),
}


DASHES = ["-", (0, (6, 2)), (0, (2, 1.5)), (0, (6, 2, 2, 2)), (0, (1, 1)), (0, (8, 3)), "-", (0, (3, 3))]


def series_style(i: int) -> dict:
    """i. seriye sabit renk + çizgi deseni (renk tek başına kimlik taşımaz)."""
    return dict(color=SERIES[i % len(SERIES)], linestyle=DASHES[i % len(DASHES)])


def _style_for(name: str, i: int) -> dict:
    return CONTROLLER_STYLE.get(name, series_style(i))


def plot_panels(
    panels: list[tuple[str, list[tuple]]],
    title: str,
    path: str | Path,
    xlabel: str = "Zaman [s]",
    events: list[tuple[float, str]] | None = None,
    figsize: tuple[float, float] | None = None,
    reference_label: str = "Gerçek",
) -> Path:
    """Genel çok panelli zaman serisi grafiği.

    panels: [(y_etiketi, [(t, y, etiket, stil_dict | None), ...]), ...]
    Etiketi ``reference_label`` olan seri koyu gri ve kalın çizilir (gerçek değer).
    """
    apply_theme()
    n = len(panels)
    fig, axes = plt.subplots(n, 1, figsize=figsize or (8, 2.2 * n + 0.8), sharex=True, squeeze=False)
    axes = axes[:, 0]
    for ax, (ylabel, series) in zip(axes, panels):
        for i, (t, y, label, style) in enumerate(series):
            if label == reference_label:
                ax.plot(t, y, color=TEXT_2, linewidth=2.6, alpha=0.45, label=label, zorder=1)
            else:
                ax.plot(t, y, label=label, **(style or series_style(i)), zorder=2)
        ax.set_ylabel(ylabel)
        if events:
            _mark_events(ax, events)
    axes[-1].set_xlabel(xlabel)
    # Lejant: tüm panellerdeki benzersiz etiketler, başlığın altında tek satır
    seen, handles, labels = set(), [], []
    for ax in axes:
        for h, lab in zip(*ax.get_legend_handles_labels()):
            if lab not in seen:
                seen.add(lab)
                handles.append(h)
                labels.append(lab)
    if events:
        for t_e, txt in events:
            axes[0].annotate(txt, (t_e, 1.0), xycoords=("data", "axes fraction"), fontsize=7.5,
                             color=TEXT_2, xytext=(3, -10), textcoords="offset points")
    ncol = min(len(labels), 4)
    rows = int(np.ceil(len(labels) / ncol))
    top = 1 - (0.45 + 0.22 * rows) / fig.get_figheight()
    fig.legend(handles, labels, loc="upper right", ncol=ncol, bbox_to_anchor=(0.99, 1 - 0.4 / fig.get_figheight()))
    fig.suptitle(title, color=TEXT, fontsize=11, fontweight="bold", x=0.02, y=0.995, ha="left")
    fig.tight_layout(rect=(0, 0, 1, top - 0.03))
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=150)
    plt.close(fig)
    return path


def apply_theme() -> None:
    plt.rcParams.update(
        {
            "figure.facecolor": SURFACE,
            "axes.facecolor": SURFACE,
            "savefig.facecolor": SURFACE,
            "axes.edgecolor": AXIS,
            "axes.labelcolor": TEXT_2,
            "axes.titlecolor": TEXT,
            "axes.grid": True,
            "grid.color": GRID,
            "grid.linewidth": 0.6,
            "axes.spines.top": False,
            "axes.spines.right": False,
            "xtick.color": MUTED,
            "ytick.color": MUTED,
            "xtick.labelcolor": TEXT_2,
            "ytick.labelcolor": TEXT_2,
            "legend.frameon": False,
            "legend.labelcolor": TEXT,
            "font.size": 9,
            "axes.titlesize": 10,
            "axes.titleweight": "bold",
            "lines.linewidth": 1.6,
        }
    )


def _mark_events(ax, events):
    for t_e, _ in events:
        ax.axvline(t_e, color=MUTED, linewidth=0.8, linestyle=":", zorder=0)


def plot_comparison(results: list[SimResult], title: str, path: str | Path) -> Path:
    """Aynı senaryoda kontrolcü karşılaştırması: θ, x, ẋ ve τ (paylaşımlı zaman ekseni)."""
    apply_theme()
    fig, axes = plt.subplots(4, 1, figsize=(8, 8.5), sharex=True)
    ref = results[0]
    panels = [
        ("Eğim açısı θ [°]", lambda r: np.degrees(r.s[:, 1]), None),
        ("Konum x [m]", lambda r: r.s[:, 0], lambda r: r.x_ref),
        ("Hız ẋ [m/s]", lambda r: r.s[:, 2], lambda r: r.v_ref),
        ("Uygulanan tork τ [N·m]", lambda r: r.tau, None),
    ]
    for ax, (label, f, fref) in zip(axes, panels):
        if fref is not None:
            ax.plot(ref.t, fref(ref), color=TEXT_2, linestyle=(0, (4, 3)), linewidth=1.2, label="Referans")
        for i, r in enumerate(results):
            lbl = r.controller + (" (düştü)" if r.fallen else "")
            twin = next((q.controller for q in results[:i]
                         if len(q.t) == len(r.t) and np.allclose(q.s, r.s, rtol=0, atol=2e-3)), None)
            if twin:  # (neredeyse) aynı yörünge: öncekinin altında kalıp görünmez
                lbl += f" (≈ {twin}, çakışık)"
            ax.plot(r.t, f(r), label=lbl, **_style_for(r.controller, i))
        ax.set_ylabel(label)
        _mark_events(ax, ref.events)
    axes[3].axhline(0, color=AXIS, linewidth=0.8)
    axes[0].axhline(0, color=AXIS, linewidth=0.8)
    axes[-1].set_xlabel("Zaman [s]")
    for t_e, txt in ref.events:
        axes[0].annotate(txt, (t_e, 1.0), xycoords=("data", "axes fraction"), fontsize=8,
                         color=TEXT_2, xytext=(3, -10), textcoords="offset points")
    handles, labels = axes[1].get_legend_handles_labels()  # referans dahil
    fig.legend(handles, labels, loc="upper right", ncol=len(labels), bbox_to_anchor=(0.99, 0.965))
    fig.suptitle(title, color=TEXT, fontsize=11, fontweight="bold", x=0.02, y=0.99, ha="left")
    fig.tight_layout(rect=(0, 0, 1, 0.945))
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=150)
    plt.close(fig)
    return path


def plot_sweep(
    values: np.ndarray,
    series: dict[str, np.ndarray],
    fallen: dict[str, np.ndarray],
    xlabel: str,
    ylabel: str,
    title: str,
    path: str | Path,
    threshold: float | None = None,
    threshold_label: str = "",
) -> Path:
    """Parametre taraması: her kontrolcü için metrik–parametre eğrisi; düşme ×."""
    apply_theme()
    fig, ax = plt.subplots(figsize=(7, 3.8))
    drawn: list[tuple[str, np.ndarray]] = []
    for i, (name, y) in enumerate(series.items()):
        st = _style_for(name, i)
        # Birebir aynı sonuç veren seri, öncekinin altında kalıp görünmez → etikette belirt
        same = next((n for n, yy in drawn
                     if np.allclose(yy, y, rtol=0.02, atol=0.02 * (np.nanmax(np.abs(y)) + 1e-9), equal_nan=True)), None)
        label = f"{name} (≈ {same}, çakışık)" if same else name
        ax.plot(values, y, marker="o", markersize=5, label=label, **st,
                markeredgecolor=SURFACE, markeredgewidth=1.0)
        drawn.append((name, np.asarray(y, float)))
        f = fallen[name]
        if np.any(f):
            ax.plot(values[f], y[f], linestyle="none", marker="X", markersize=9, color=st["color"],
                    markeredgecolor=SURFACE, markeredgewidth=1.0)
    if threshold is not None:
        ax.axhline(threshold, color=MUTED, linestyle=":", linewidth=1)
        ax.annotate(threshold_label, (values[0], threshold), fontsize=8, color=TEXT_2,
                    xytext=(2, 3), textcoords="offset points")
    ax.set_xlabel(xlabel)
    ax.set_ylabel(ylabel)
    ax.legend(loc="upper left")
    ax.set_title(title, loc="left")
    fig.tight_layout()
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=150)
    plt.close(fig)
    return path
