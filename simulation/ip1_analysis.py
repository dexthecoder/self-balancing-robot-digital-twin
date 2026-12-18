"""İP1 model analizi → results/ip1/ (doğrusal model, kutup haritası, doğrusallaştırma geçerliliği).

Kullanım: python simulation/ip1_analysis.py [--sympy]
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

import matplotlib  # noqa: E402

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from scipy.integrate import solve_ivp  # noqa: E402

from sbr.model import (  # noqa: E402
    DEFAULT_PARAMS,
    GROUNDS,
    GroundParams,
    TH,
    WIPModel,
    equilibrium,
    linearize,
    slope_limits,
    to6,
    upright_state,
)

OUT = ROOT / "results" / "ip1"


def _matrix_md(M: np.ndarray, rows, cols) -> str:
    head = "| | " + " | ".join(cols) + " |\n|---|" + "---|" * len(cols) + "\n"
    body = "".join(
        f"| **{r}** | " + " | ".join(f"{v:.4g}" for v in row) + " |\n" for r, row in zip(rows, M)
    )
    return head + body


def write_linear_model_report() -> None:
    p = DEFAULT_PARAMS
    ss = linearize(p)
    names = ["s", "θ", "ψ", "ṡ", "θ̇", "ψ̇"]
    lines = ["# İP1 — Doğrusallaştırılmış model (düz zemin, dik denge)\n",
             "Otomatik üretilmiştir: `python simulation/ip1_analysis.py`\n",
             "## Parametreler\n", "| Parametre | Değer |", "|---|---|"]
    for k, v in p.as_dict().items():
        lines.append(f"| {k} | {v:.5g} |")
    m = p.motor
    lines += [f"| τ_max (teker başına) | {m.torque_max:.3f} N·m |",
              f"| yüksüz teker hızı | {m.no_load_speed:.1f} rad/s "
              f"({m.no_load_speed * p.r:.2f} m/s) |", ""]
    lines += ["## Sürekli zaman durum-uzay modeli  δẋ = A δx + B δu\n",
              "x = [s, θ, ψ, ṡ, θ̇, ψ̇], u = [τ_R, τ_L]\n", "### A\n",
              _matrix_md(ss.A, names, names), "### B\n", _matrix_md(ss.B, names, ["τ_R", "τ_L"]),
              "### E (itme kuvveti, h = 0.15 m)\n", _matrix_md(ss.E, names, ["F_d"])]
    poles = np.sort_complex(ss.poles)
    lines += ["## Açık çevrim kutupları\n",
              ", ".join(f"{z.real:+.3f}" + (f"{z.imag:+.3f}j" if abs(z.imag) > 1e-9 else "")
                        for z in poles), ""]
    fast = poles.real.max()
    lines += [f"- Kararsız kutup: **{fast:.2f} 1/s** → hata her {np.log(2) / fast * 1e3:.0f} ms'de"
              " ikiye katlanır.",
              f"- Kontrol edilebilir: **{ss.is_controllable()}**; enkoder + jiroskop ile "
              f"gözlenebilir: **{ss.is_observable()}**",
              f"- İleri–yunuslama alt sistemi kontrol edilebilir: "
              f"{ss.pitch_subsystem().is_controllable()}; sapma alt sistemi: "
              f"{ss.yaw_subsystem().is_controllable()}", ""]
    lim = slope_limits(p, GROUNDS["beton"])
    lines += ["## Eğimde statik denge sınırları (beton)\n", "| Sınır | Açı |", "|---|---|"]
    lines += [f"| {k} | {np.degrees(v):.1f}° |" for k, v in lim.items()]
    lines += ["", "## Eğimde denge noktası\n", "| α | θ* (normale göre) | θ* − α (düşeye göre) |"
              " τ_Σ* | kararsız kutuplar |", "|---|---|---|---|---|"]
    for deg in (0, 5, 10, 15, 20):
        a = np.radians(deg)
        x_eq, u_eq = equilibrium(p, a)
        un = np.sort(linearize(p, a).poles.real)
        un = un[un > 1e-6]
        lines.append(f"| {deg}° | {np.degrees(x_eq[TH]):.2f}° | {np.degrees(x_eq[TH] - a):.2f}° |"
                     f" {u_eq.sum():.3f} N·m | {', '.join(f'{v:.2f}' for v in un)} |")
    lines.append("\nEğimde ikinci kararsız kutup sapma eksenindedir: yokuşa doğru eğik "
                 "gövdenin ağırlık bileşeni robotu yokuş aşağı döndürmeye çalışır.")
    (OUT / "dogrusal_model.md").write_text("\n".join(lines) + "\n", encoding="utf-8")


def plot_linearization_validity() -> None:
    """Kontrolsüz düşmede doğrusal modelin hangi açıya kadar geçerli olduğu."""
    p = DEFAULT_PARAMS
    model = WIPModel(p, GroundParams(c_rr=0.0), coulomb=False)
    ss = linearize(p)
    fig, axs = plt.subplots(1, 2, figsize=(11, 4))
    for i, deg in enumerate((1, 5, 15, 30)):
        x0 = upright_state(np.radians(deg))
        T = 0.8
        ev = lambda t, x: abs(x[TH]) - np.pi / 2  # noqa: E731
        ev.terminal = True
        nl = solve_ivp(lambda t, x: model.derivative(x, np.zeros(2)), (0, T), x0,
                       max_step=1e-3, events=ev)
        lin = solve_ivp(lambda t, z: ss.A @ z, (0, nl.t[-1]), to6(x0), t_eval=nl.t)
        c = f"C{i}"
        axs[0].plot(nl.t, np.degrees(nl.y[TH]), color=c, label=f"θ₀={deg}° doğrusal olmayan")
        axs[0].plot(lin.t, np.degrees(lin.y[1]), "--", color=c, label=f"θ₀={deg}° doğrusal")
        rel = np.abs(lin.y[1] - nl.y[TH]) / np.maximum(np.abs(nl.y[TH]), 1e-9)
        axs[1].plot(np.degrees(np.abs(nl.y[TH])), 100 * rel, color=c, label=f"θ₀={deg}°")
    axs[0].set_ylim(0, 95)
    axs[0].set_xlabel("t [s]")
    axs[0].set_ylabel("θ [°]")
    axs[0].set_title("Kontrolsüz düşme")
    axs[0].legend(fontsize=7)
    axs[1].set_xlabel("|θ| [°] (doğrusal olmayan)")
    axs[1].set_ylabel("doğrusal model bağıl hatası [%]")
    axs[1].set_xlim(0, 60)
    axs[1].set_ylim(0, 50)
    axs[1].axhline(5, color="k", ls=":", lw=0.8)
    axs[1].set_title("Doğrusallaştırma hatası, ulaşılan açıya göre")
    axs[1].legend(fontsize=8)
    for a in axs:
        a.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(OUT / "dogrusallastirma_gecerliligi.png", dpi=120)
    plt.close(fig)


def plot_pole_map() -> None:
    p = DEFAULT_PARAMS
    fig, axs = plt.subplots(1, 3, figsize=(14, 4))
    # (a) yük kütlesi (h = 0.25 m)
    masses = np.linspace(0, 2.0, 21)
    unstable = [linearize(p.with_payload(m, 0.25)).poles.real.max() for m in masses]
    axs[0].plot(masses, unstable, "o-")
    axs[0].set_xlabel("ek yük [kg] (aks üstü 25 cm)")
    axs[0].set_ylabel("kararsız kutup [1/s]")
    axs[0].set_title("Yük kütlesinin etkisi")
    # (b) yük yüksekliği
    heights = np.linspace(0.0, 0.4, 21)
    for m, c in ((0.5, "C0"), (1.0, "C1")):
        axs[1].plot(heights, [linearize(p.with_payload(m, h)).poles.real.max() for h in heights],
                    "o-", color=c, label=f"{m} kg")
    axs[1].set_xlabel("yük yüksekliği [m]")
    axs[1].set_title("KM yüksekliğinin etkisi")
    axs[1].legend()
    # (c) eğim: yunuslama ve sapma eksenlerinin kararsız kutupları
    slopes = np.linspace(0, 25, 26)
    pitch, yaw = [], []
    for deg in slopes:
        ss = linearize(p, np.radians(deg))
        w, V = np.linalg.eig(ss.A)
        yaw_mode = np.abs(V[2]) + np.abs(V[5]) > 0.5 * np.abs(V).sum(axis=0)
        pitch.append(w.real[~yaw_mode].max())
        yaw.append(w.real[yaw_mode].max())
    axs[2].plot(slopes, pitch, "o-", label="yunuslama (düşme) modu")
    axs[2].plot(slopes, yaw, "s-", label="sapma (yokuş aşağı dönme) modu")
    axs[2].axhline(0, color="k", lw=0.8)
    axs[2].set_xlabel("zemin eğimi α [°]")
    axs[2].set_ylabel("en büyük Re(λ) [1/s]")
    axs[2].set_title("Eğimin etkisi (yokuş yukarı bakarken)")
    axs[2].legend(fontsize=8)
    for a in axs:
        a.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(OUT / "kutup_haritasi.png", dpi=120)
    plt.close(fig)


def write_symbolic() -> None:
    import sympy as sp

    from sbr.model import derivation as dv

    M, rhs = dv.derive()
    Mp = sp.simplify(dv.as_plain_symbols(M))
    terms = [sp.collect(sp.expand(sp.expand_trig(dv.as_plain_symbols(e))),
                        [dv.sd, dv.thd, dv.psid]) for e in rhs]
    out = ["SymPy ile Lagrange–d'Alembert türetmesi:  M(θ) ν̇ = sağ taraf,  ν = (ṡ, θ̇, ψ̇)",
           "(sd = ṡ, thd = θ̇, psid = ψ̇)", "", "Kütle matrisi M(θ):"]
    for i in range(3):
        for j in range(3):
            if Mp[i, j] != 0:
                out.append(f"  M[{i},{j}] = {Mp[i, j]}")
    out.append("")
    for name, e in zip(("s", "θ", "ψ"), terms):
        out += [f"Sağ taraf ({name}):", f"  {e}", ""]
    out += ["LaTeX:", f"M = {sp.latex(Mp)}"]
    out += [f"rhs_{n} = {sp.latex(e)}" for n, e in zip(("s", "theta", "psi"), terms)]
    (OUT / "turetilen_denklemler.txt").write_text("\n".join(out) + "\n", encoding="utf-8")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("--sympy", action="store_true", help="sembolik türetmeyi de yaz (~30 s)")
    args = ap.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    write_linear_model_report()
    plot_linearization_validity()
    plot_pole_map()
    if args.sympy:
        write_symbolic()
    print(f"İP1 çıktıları: {OUT}")
    print((OUT / "dogrusal_model.md").read_text(encoding="utf-8"))


if __name__ == "__main__":
    main()
