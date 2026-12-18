"""İP1 testleri: türetme ↔ kod eşdeğerliği, enerji korunumu, denge, doğrusallaştırma."""

from dataclasses import replace

import numpy as np
import pytest
from scipy.integrate import solve_ivp

from sbr.model import (
    DEFAULT_PARAMS,
    GROUNDS,
    GroundParams,
    Disturbance,
    TH,
    THD,
    WIPModel,
    equilibrium,
    linearize,
    linearize_analytic,
    slope_limits,
    to6,
    to8,
    upright_state,
)

FRICTIONLESS_GROUND = GroundParams("ideal", mu=1.0, c_rr=0.0, b_g=0.0)
P_FRICTIONLESS = replace(DEFAULT_PARAMS, motor=replace(DEFAULT_PARAMS.motor, b_m=0.0))


@pytest.fixture(scope="module")
def symbolic():
    sp = pytest.importorskip("sympy")
    from sbr.model import derivation as dv

    M, rhs = dv.derive()
    th, ps = sp.symbols("theta psi", real=True)
    syms = [
        dv.m_b, dv.m_w, dv.l, dv.r, dv.d, dv.g, dv.alpha,
        dv.I_bx, dv.I_by, dv.I_bz, dv.I_wa, dv.I_wd, dv.J_r,
        dv.tau_R, dv.tau_L, dv.F_d, dv.h_d, dv.tau_dpsi, dv.tau_dtheta,
        th, ps, dv.sd, dv.thd, dv.psid,
    ]
    fM = sp.lambdify(syms, dv.as_plain_symbols(M), "numpy")
    frhs = sp.lambdify(syms, dv.as_plain_symbols(rhs), "numpy")
    return fM, frhs


def test_symbolic_derivation_matches_numeric_model(symbolic):
    fM, frhs = symbolic
    rng = np.random.default_rng(0)
    p = P_FRICTIONLESS
    for _ in range(20):
        alpha = rng.uniform(-0.3, 0.3)
        model = WIPModel(p, FRICTIONLESS_GROUND, slope=alpha)
        x = rng.normal(size=8)
        tau = rng.normal(size=2)
        dist = Disturbance(push_force=rng.normal(), push_height=0.2,
                           pitch_torque=rng.normal(), yaw_torque=rng.normal())
        args = [
            p.m_b, p.m_w, p.l, p.r, p.d, p.g, alpha,
            p.I_bx, p.I_by, p.I_bz, p.I_wa, p.I_wd, p.J_r,
            tau[0], tau[1], dist.push_force, dist.push_height, dist.yaw_torque,
            dist.pitch_torque, x[1], x[2], x[3], x[4], x[5],
        ]
        M_sym = np.array(fM(*args), dtype=float)
        rhs_sym = np.array(frhs(*args), dtype=float).ravel()
        M_num = model.mass_matrix(x[1])
        rhs_num = model.bias(x) + model.generalized_forces(x, tau, dist)
        np.testing.assert_allclose(M_num, M_sym, rtol=1e-10, atol=1e-12)
        np.testing.assert_allclose(rhs_num, rhs_sym, rtol=1e-9, atol=1e-10)


@pytest.mark.parametrize("alpha", [0.0, 0.15])
def test_energy_is_conserved_without_friction_or_input(alpha):
    model = WIPModel(P_FRICTIONLESS, FRICTIONLESS_GROUND, slope=alpha)
    x0 = upright_state(0.4, s_dot=0.3, psi_dot=2.0, theta_dot=-0.5)
    sol = solve_ivp(lambda t, x: model.derivative(x, np.zeros(2)), (0, 2.0), x0,
                    rtol=1e-11, atol=1e-12)
    E = np.array([model.total_energy(x) for x in sol.y.T])
    assert np.ptp(E) < 1e-7 * max(1.0, abs(E[0]))


def test_friction_dissipates_energy():
    model = WIPModel(DEFAULT_PARAMS, GROUNDS["hali"])
    x0 = upright_state(0.2, s_dot=0.5, psi_dot=1.0)
    sol = solve_ivp(lambda t, x: model.derivative(x, np.zeros(2)), (0, 0.5), x0,
                    rtol=1e-9, atol=1e-10, max_step=1e-3)
    E = np.array([model.total_energy(x) for x in sol.y.T])
    assert np.all(np.diff(E) <= 1e-9)


@pytest.mark.parametrize("deg", [-8.0, 0.0, 3.0, 10.0])
def test_equilibrium_is_stationary(deg):
    alpha = np.radians(deg)
    model = WIPModel(DEFAULT_PARAMS, GROUNDS["beton"], slope=alpha)
    x_eq, u_eq = equilibrium(DEFAULT_PARAMS, alpha)
    np.testing.assert_allclose(model.derivative(x_eq, u_eq), 0.0, atol=1e-12)
    # gövde düşeye göre yokuş yukarı eğilir
    assert np.sign(x_eq[TH] - alpha) == np.sign(alpha)


def test_equilibrium_impossible_beyond_geometric_limit():
    heavy_wheels = replace(DEFAULT_PARAMS, m_w=2.0, l=0.02)
    lim = slope_limits(heavy_wheels)["geometrik"]
    assert lim < np.pi / 2
    with pytest.raises(ValueError):
        equilibrium(heavy_wheels, lim + 0.05)


def test_numeric_linearization_matches_analytic():
    num = linearize(DEFAULT_PARAMS)
    ana = linearize_analytic(DEFAULT_PARAMS)
    np.testing.assert_allclose(num.A, ana.A, atol=1e-6)
    np.testing.assert_allclose(num.B, ana.B, atol=1e-6)
    np.testing.assert_allclose(num.E, ana.E, atol=1e-6)


def test_open_loop_has_one_unstable_pole_and_is_controllable():
    ss = linearize(DEFAULT_PARAMS)
    poles = ss.poles
    assert np.sum(poles.real > 1e-6) == 1
    p = DEFAULT_PARAMS
    # Kaba üst sınır: noktasal sarkaç √(g/l)
    assert poles.real.max() < np.sqrt(p.g / p.l)
    assert ss.is_controllable()
    assert ss.is_observable()
    assert ss.pitch_subsystem().is_controllable()
    assert ss.yaw_subsystem().is_controllable()


def test_higher_payload_slows_falling_mode():
    base = linearize(DEFAULT_PARAMS).poles.real.max()
    tall = linearize(DEFAULT_PARAMS.with_payload(0.5, 0.25)).poles.real.max()
    assert tall < base  # yüksek KM → daha yavaş düşer (daha büyük zaman sabiti)


def test_payload_composition():
    p = DEFAULT_PARAMS
    assert p.with_payload(0.0, 0.3) is p
    q = p.with_payload(0.8, 0.2)
    assert q.m_b == pytest.approx(p.m_b + 0.8)
    assert q.l == pytest.approx((p.m_b * p.l + 0.8 * 0.2) / (p.m_b + 0.8))
    # Aksa göre pitch ataleti korunmalı: I_by + m l² toplanır
    assert q.I_by + q.m_b * q.l**2 == pytest.approx(p.I_by + p.m_b * p.l**2 + 0.8 * 0.2**2)


def test_nonlinear_and_linear_agree_for_small_angles():
    p = DEFAULT_PARAMS
    model = WIPModel(p, GroundParams(c_rr=0.0), coulomb=False)
    ss = linearize(p)
    x0 = upright_state(0.005)
    T = 0.3
    nl = solve_ivp(lambda t, x: model.derivative(x, np.zeros(2)), (0, T), x0, rtol=1e-10)
    lin = solve_ivp(lambda t, z: ss.A @ z, (0, T), to6(x0), rtol=1e-10)
    th_nl, th_lin = nl.y[TH, -1], lin.y[1, -1]
    assert abs(th_nl - th_lin) < 0.02 * abs(th_lin)


def test_contact_at_rest():
    model = WIPModel(DEFAULT_PARAMS)
    x = upright_state()
    c = model.contact(x, model.accelerations(x, np.zeros(2)))
    assert c.normal_force == pytest.approx(DEFAULT_PARAMS.M_total * DEFAULT_PARAMS.g)
    assert abs(c.traction_force) < 1e-12
    assert not c.slipping and not c.lift_off


def test_state_conversion_roundtrip():
    x6 = np.arange(6.0)
    np.testing.assert_array_equal(to6(to8(x6)), x6)
    assert to8(x6)[THD] == x6[4]
