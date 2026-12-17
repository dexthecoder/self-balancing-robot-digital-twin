"""İP4 kontrolcü testleri: doğrusal kararlılık ve doğrusal olmayan tesiste davranış."""

import numpy as np
import pytest

from sbr.controllers import CONTROLLERS, CascadedPID, LQRController
from sbr.dynamics import discretize, linearize
from sbr.metrics import compute_metrics
from sbr.params import RobotParams
from sbr.scenarios import make_scenario
from sbr.simulator import simulate

P = RobotParams()
DT = 5e-3


def test_lqr_closed_loop_is_stable():
    for integral in (False, True):
        c = LQRController(P, DT, integral=integral)
        z = np.linalg.eigvals(c.Ad - c.Bd @ c.K)
        assert np.max(np.abs(z)) < 1.0


def test_pid_equivalent_state_feedback_is_stable():
    A, B = linearize(P)
    Ad, Bd = discretize(A, B, DT)
    K = CascadedPID(P, DT).equivalent_state_feedback()
    z = np.linalg.eigvals(Ad - Bd @ K[None, :])
    assert np.max(np.abs(z)) < 1.0


def test_pid_large_velocity_gain_destabilizes_inner_loop():
    """Bilinen sınırlama: kv büyüdükçe iç döngü kararsızlaşır (docs/02_kontrol.md)."""
    A, B = linearize(P)
    Ad, Bd = discretize(A, B, DT)
    K = CascadedPID(P, DT, kv=0.6).equivalent_state_feedback()
    assert np.max(np.abs(np.linalg.eigvals(Ad - Bd @ K[None, :]))) > 1.0


@pytest.mark.parametrize("name", list(CONTROLLERS))
def test_recovers_from_initial_tilt(name):
    res = simulate(CONTROLLERS[name](P, DT), make_scenario("D1", theta0_deg=10.0))
    assert not res.fallen
    assert abs(np.degrees(res.s[-1, 1])) < 0.5
    assert abs(res.s[-1, 0]) < 0.05


@pytest.mark.parametrize("name", list(CONTROLLERS))
def test_tracks_trapezoid_reference(name):
    res = simulate(CONTROLLERS[name](P, DT), make_scenario("D2"))
    m = compute_metrics(res)
    assert not m["fallen"]
    assert abs(m["x_err_final_m"]) < 0.05


def test_integral_action_removes_slope_offset():
    """Eğimde LQR kalıcı konum hatası bırakır, LQI bunu giderir."""
    sc = make_scenario("D5")
    e_lqr = compute_metrics(simulate(LQRController(P, DT), sc))["x_err_final_m"]
    e_lqi = compute_metrics(simulate(LQRController(P, DT, integral=True), sc))["x_err_final_m"]
    assert abs(e_lqi) < 0.5 * abs(e_lqr)


def test_controller_output_respects_torque_limit():
    c = LQRController(P, DT)
    assert abs(c.compute(0.0, np.array([0.0, 0.5, 0.0, 0.0]), 0.0, 0.0)) <= P.tau_max
    pid = CascadedPID(P, DT)
    assert abs(pid.compute(0.0, np.array([0.0, 0.5, 0.0, 0.0]), 0.0, 0.0)) <= P.tau_max
