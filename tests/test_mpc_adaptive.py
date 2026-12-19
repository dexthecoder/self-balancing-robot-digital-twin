"""İP4 (MPC) ve İP5 (RLS + adaptif LQR) testleri."""

import numpy as np
import pytest

from sbr.controllers import LQRController
from sbr.controllers.adaptive import AdaptiveLQR
from sbr.controllers.mpc import MPCController
from sbr.metrics import compute_metrics
from sbr.params import RobotParams
from sbr.scenarios import make_scenario
from sbr.simulator import simulate
from sbr.sysid import RLSEstimator, params_to_theta, theta_to_params

P = RobotParams()
DT = 5e-3
LOADED = P.with_payload(1.0, 0.30)


# ---------------------------------------------------------------- RLS ---- #
def test_theta_params_round_trip():
    th = params_to_theta(LOADED)
    p2 = theta_to_params(th, P)
    assert p2.M == pytest.approx(LOADED.M)
    assert p2.l == pytest.approx(LOADED.l)
    assert p2.J_b == pytest.approx(LOADED.J_b)


def _offline_rls(true_p, init_p):
    sc = make_scenario("D2")
    sc.plant = lambda t: true_p
    res = simulate(LQRController(true_p, DT, integral=True), sc)
    rls = RLSEstimator(init_p, DT)
    ci = res.ctrl_idx
    for k, i in enumerate(ci):
        rls.update(res.s[i], res.tau_cmd[ci[k - 1]] if k > 0 else 0.0)
    return rls


def test_regression_is_unbiased_when_started_at_truth():
    rls = _offline_rls(LOADED, LOADED)
    assert np.allclose(rls.theta[:3], params_to_theta(LOADED)[:3], rtol=0.01)


def test_rls_converges_from_nominal_to_loaded_plant():
    rls = _offline_rls(LOADED, P)
    assert np.allclose(rls.theta[:3], params_to_theta(LOADED)[:3], rtol=0.05)


# ----------------------------------------------------------- Adaptif ---- #
def test_adaptive_survives_payload_that_fixed_lqi_cannot():
    sc = lambda: make_scenario("D4", payload_kg=1.0, payload_h=0.30)  # noqa: E731
    assert simulate(LQRController(P, DT, integral=True), sc()).fallen
    c = AdaptiveLQR(P, DT)
    res = simulate(c, sc())
    assert not res.fallen
    assert c.rls.params().M == pytest.approx(LOADED.M, rel=0.1)


def test_adaptive_rejects_transient_push():
    c = AdaptiveLQR(P, DT)
    simulate(c, make_scenario("D3"))
    assert c.rls.n_rejected >= 1
    assert np.allclose(c.rls.theta[:3], params_to_theta(P)[:3], rtol=0.05)


def test_adaptive_learns_slope_disturbance():
    c = AdaptiveLQR(P, DT)
    res = simulate(c, make_scenario("D5"))
    true_dx = (P.M + P.m_w) * P.g * np.sin(np.radians(6.0))
    assert not res.fallen
    assert c.rls.disturbance_force == pytest.approx(true_dx, rel=0.15)


# --------------------------------------------------------------- MPC ---- #
def test_mpc_equals_lqi_when_constraints_inactive():
    m_mpc = compute_metrics(simulate(MPCController(P, DT), make_scenario("D2")))
    m_lqi = compute_metrics(simulate(LQRController(P, DT, integral=True), make_scenario("D2")))
    assert m_mpc["x_err_rms_m"] == pytest.approx(m_lqi["x_err_rms_m"], rel=0.02)
    assert m_mpc["theta_max_deg"] == pytest.approx(m_lqi["theta_max_deg"], rel=0.02)


def test_mpc_constraint_handling_prevents_fall():
    sc = lambda: make_scenario("D3", push_N=18.0)  # noqa: E731
    assert simulate(LQRController(P, DT, integral=True), sc()).fallen
    res = simulate(MPCController(P, DT), sc())
    assert not res.fallen
    assert compute_metrics(res)["theta_max_deg"] < 22.0


def test_event_triggered_adaptive_does_no_harm_with_realistic_sensing():
    """Gerçekçi algılamada (yanlı RLS) temkinli mod nominal LQI ile aynı davranmalı."""
    from sbr.estimation import KalmanFilter
    from sbr.sensors import SensorSuite

    def run(ctrl):
        sc = make_scenario("D4")
        sc.sensor_delay = 0.005
        est = KalmanFilter(P, DT, delay_comp=0.005, acc_model="tilt")
        return compute_metrics(simulate(ctrl, sc, estimator=est, sensors=SensorSuite()))

    m_lqi = run(LQRController(P, DT, integral=True))
    m_ada = run(AdaptiveLQR(P, DT, event_triggered=True))
    assert m_ada["energy_J"] == pytest.approx(m_lqi["energy_J"], rel=0.05)
    assert m_ada["saturation_pct"] <= m_lqi["saturation_pct"] + 1.0
