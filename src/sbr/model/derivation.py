"""İP1 — Hareket denklemlerinin SymPy ile türetilmesi (Lagrange–d'Alembert).

Kaymadan yuvarlanma kısıtı holonomik olmadığından denklemler tam koordinatlarda
yazılır, kısıt kuvvetleri Sᵀ ile yok edilir. Sonuç: M(θ) ν̇ = rhs, ν = (ṡ, θ̇, ψ̇).
Çalıştırma (src/ içinden): python -m sbr.model.derivation
"""

from __future__ import annotations

from functools import lru_cache

import sympy as sp

# --- Semboller -------------------------------------------------------------
t = sp.symbols("t", real=True)
m_b, m_w, l, r, d, g, alpha = sp.symbols("m_b m_w l r d g alpha", positive=True)
I_bx, I_by, I_bz, I_wa, I_wd, J_r = sp.symbols(
    "I_bx I_by I_bz I_wa I_wd J_r", positive=True
)
tau_R, tau_L, F_d, h_d, tau_dpsi, tau_dtheta = sp.symbols(
    "tau_R tau_L F_d h_d tau_dpsi tau_dtheta", real=True
)

# Tam koordinatlar
X, Y, psi, theta, phi_R, phi_L = (
    sp.Function(n)(t) for n in ("X", "Y", "psi", "theta", "phi_R", "phi_L")
)
q = sp.Matrix([X, Y, psi, theta, phi_R, phi_L])
qd = q.diff(t)
qdd = qd.diff(t)

# İndirgenmiş (kısıtlı) hızlar ν = (ṡ, θ̇, ψ̇) ve ivmeler
sd, thd, psid = sp.symbols("sd thd psid", real=True)
sdd, thdd, psidd = sp.symbols("sdd thdd psidd", real=True)
nu = sp.Matrix([sd, thd, psid])
nud = sp.Matrix([sdd, thdd, psidd])


def _kinematics():
    """Konumlar, hızlar ve enerji ifadeleri (P çerçevesinde)."""
    e_h = sp.Matrix([sp.cos(psi), sp.sin(psi), 0])   # ileri (heading)
    e_l = sp.Matrix([-sp.sin(psi), sp.cos(psi), 0])  # sol (lateral)
    e_z = sp.Matrix([0, 0, 1])

    p_axle = sp.Matrix([X, Y, r])
    p_body = p_axle + l * sp.sin(theta) * e_h + l * sp.cos(theta) * e_z
    p_wL = p_axle + (d / 2) * e_l
    p_wR = p_axle - (d / 2) * e_l

    v_body = p_body.diff(t)
    v_wL = p_wL.diff(t)
    v_wR = p_wR.diff(t)

    # Gövde açısal hızı, gövde çerçevesinde (b_x: roll, b_y: pitch, b_z: yaw)
    thd_, psid_ = theta.diff(t), psi.diff(t)
    w_body = sp.Matrix([-psid_ * sp.sin(theta), thd_, psid_ * sp.cos(theta)])
    T_body = sp.Rational(1, 2) * m_b * v_body.dot(v_body) + sp.Rational(1, 2) * (
        I_bx * w_body[0] ** 2 + I_by * w_body[1] ** 2 + I_bz * w_body[2] ** 2
    )
    # Teker: eksenel dönme (φ̇) + düşey eksende sapma (ψ̇)
    T_wheels = (
        sp.Rational(1, 2) * m_w * (v_wL.dot(v_wL) + v_wR.dot(v_wR))
        + sp.Rational(1, 2) * I_wa * (phi_R.diff(t) ** 2 + phi_L.diff(t) ** 2)
        + I_wd * psid_**2
    )
    # Rotor ataleti (J_r = n² J_m), gövdeye göre bağıl hızla döner
    T_rotors = sp.Rational(1, 2) * J_r * (
        (phi_R.diff(t) - thd_) ** 2 + (phi_L.diff(t) - thd_) ** 2
    )
    T_wheels = T_wheels + T_rotors

    # Yerçekimi P çerçevesinde: g_P = −g (sinα, 0, cosα)
    g_vec = -g * sp.Matrix([sp.sin(alpha), 0, sp.cos(alpha)])
    V = -(m_b * g_vec.dot(p_body) + m_w * g_vec.dot(p_wL) + m_w * g_vec.dot(p_wR))
    return T_body + T_wheels, V, e_h, e_z


def _generalized_forces():
    """Motor torkları ve bozucuların genelleştirilmiş kuvvetleri (virtüel iş)."""
    _, _, e_h, e_z = _kinematics()
    p_push = sp.Matrix([X, Y, r]) + h_d * (sp.sin(theta) * e_h + sp.cos(theta) * e_z)
    v_push = p_push.diff(t)
    power = (
        tau_R * (phi_R.diff(t) - theta.diff(t))
        + tau_L * (phi_L.diff(t) - theta.diff(t))
        + F_d * e_h.dot(v_push)
        + tau_dpsi * psi.diff(t)
        + tau_dtheta * theta.diff(t)
    )
    return sp.Matrix([sp.expand(power).coeff(v) for v in qd])


def constraint_map():
    """q̇ = S(q) ν — kaymadan yuvarlanma ve diferansiyel sürüş kinematiği."""
    return sp.Matrix(
        [
            [sp.cos(psi), 0, 0],
            [sp.sin(psi), 0, 0],
            [0, 0, 1],
            [0, 1, 0],
            [1 / r, 0, d / (2 * r)],
            [1 / r, 0, -d / (2 * r)],
        ]
    )


@lru_cache(maxsize=1)
def derive():
    """İndirgenmiş denklemler: M ν̇ = rhs olacak şekilde (M, rhs)."""
    T, V, _, _ = _kinematics()
    L = T - V
    Q = _generalized_forces()

    E = sp.Matrix(
        [sp.diff(L.diff(qd[i]), t) - L.diff(q[i]) - Q[i] for i in range(len(q))]
    )

    S = constraint_map()
    qd_sub = S * nu
    qdd_sub = S.diff(t) * nu + S * nud  # Ṡ ν + S ν̇
    # Ṡ, ψ̇ içerir → ν cinsinden yaz
    subs = {}
    for i in range(len(q)):
        subs[qdd[i]] = qdd_sub[i]
    E = E.subs(subs)
    subs = {qd[i]: qd_sub[i] for i in range(len(q))}
    E = E.subs(subs)

    reduced = sp.simplify(S.T * E)  # = M ν̇ − rhs

    M = reduced.jacobian(nud)
    rhs = sp.simplify(-(reduced - M * nud))
    return sp.simplify(M), rhs


def as_plain_symbols(expr):
    """θ(t), ψ(t) fonksiyonlarını düz sembollerle değiştirir (lambdify için)."""
    th, ps = sp.symbols("theta psi", real=True)
    return expr.subs({theta: th, psi: ps})


def main() -> None:
    M, rhs = derive()
    sp.init_printing(use_unicode=True)
    names = ["s", "θ", "ψ"]
    print("Kütle matrisi M(θ):")
    sp.pprint(as_plain_symbols(M))
    print()
    for i, n in enumerate(names):
        print(f"Sağ taraf ({n} denklemi):")
        sp.pprint(sp.collect(sp.expand(as_plain_symbols(rhs[i])), [sd, thd, psid]))
        print()


if __name__ == "__main__":
    main()
