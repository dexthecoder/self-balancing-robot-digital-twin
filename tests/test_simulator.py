"""İP2 simülatör, senaryo ve metrik testleri."""

import numpy as np
import pytest

from sbr.metrics import compute_metrics, settling_time
from sbr.params import RobotParams
from sbr.scenarios import SCENARIOS, make_scenario, trapezoid_profile
from sbr.simulator import Scenario, motor_torque_limit, simulate

P = RobotParams()


class ZeroController:
    name = "zero"

    def reset(self):
        pass

    def compute(self, t, s_hat, x_ref, v_ref):
        return 0.0


class RecordingController:
    """Gördüğü ölçümleri kaydeden ve sabit tork veren kontrolcü."""

    name = "rec"

    def __init__(self, tau=0.0):
        self.tau = tau
        self.seen = []

    def reset(self):
        self.seen.clear()

    def compute(self, t, s_hat, x_ref, v_ref):
        self.seen.append((t, s_hat.copy()))
        return self.tau


def test_uncontrolled_robot_falls():
    res = simulate(ZeroController(), make_scenario("D1", theta0_deg=2.0))
    assert res.fallen
    assert res.t_fall < 1.0


def test_all_scenarios_build_and_run():
    for name in SCENARIOS:
        sc = make_scenario(name)
        sc.t_end = 0.05
        res = simulate(ZeroController(), sc)
        assert len(res.t) == 50


def test_sensor_delay_shifts_measurements():
    sc = Scenario(name="t", description="", t_end=0.2, s0=np.array([0, 0.05, 0, 0]), sensor_delay=0.02)
    rec = RecordingController()
    res = simulate(rec, sc)
    # 0.1 s'de görülen ölçüm, 0.08 s'deki gerçek duruma eşit olmalı
    t_seen, s_seen = next((t, s) for t, s in rec.seen if abs(t - 0.1) < 1e-9)
    k = int(round(0.08 / 1e-3))
    assert np.allclose(s_seen, res.s[k])


@pytest.mark.parametrize(
    "tau, w, expected",
    [
        (1.0, 0.0, P.tau_max),  # stall: tork sınırı
        (0.3, P.omega_max / 2, P.tau_max / 2),  # tork–hız eğrisi (0.25 < 0.3)
        (0.2, P.omega_max, 0.0),  # boşta hızda tork yok
        (-0.4, P.omega_max, -0.4),  # frenleme tarafı serbest
    ],
)
def test_motor_torque_limit(tau, w, expected):
    assert motor_torque_limit(tau, w, P) == pytest.approx(expected)


def test_applied_torque_never_exceeds_limit():
    res = simulate(RecordingController(tau=5.0), make_scenario("D1", theta0_deg=0.0, t_end=0.3))
    assert np.max(np.abs(res.tau)) <= P.tau_max + 1e-12


def test_trapezoid_profile_endpoints_and_consistency():
    ref = trapezoid_profile(0.5, 1.0, 0.4, 0.5)
    assert ref(0.0) == (0.0, 0.0)
    x_end, v_end = ref(ref.t_end + 1.0)
    assert x_end == pytest.approx(1.0) and v_end == 0.0
    # v_ref, x_ref'in türevi olmalı
    ts = np.linspace(0, ref.t_end + 0.5, 4001)
    xs = np.array([ref(t)[0] for t in ts])
    vs = np.array([ref(t)[1] for t in ts])
    assert np.allclose(np.gradient(xs, ts), vs, atol=5e-3)
    assert np.max(vs) == pytest.approx(0.4)


def test_triangular_profile_for_short_distance():
    ref = trapezoid_profile(0.0, 0.05, 0.4, 0.5)
    vs = [ref(t)[1] for t in np.linspace(0, ref.t_end, 500)]
    assert max(vs) < 0.4
    assert ref(ref.t_end + 0.1)[0] == pytest.approx(0.05)


def test_settling_time():
    t = np.linspace(0, 1, 11)
    e = np.array([5, 4, 3, 2, 0.5, -0.5, 0.2, 0, 0, 0, 0])
    assert settling_time(t, e, 1.0) == pytest.approx(0.4)
    assert settling_time(t, np.zeros(11), 1.0) == 0.0
    assert np.isnan(settling_time(t, np.ones(11) * 2, 1.0))


def test_metrics_keys_on_short_run():
    res = simulate(ZeroController(), make_scenario("D3", t_end=0.2))
    m = compute_metrics(res)
    assert not m["fallen"]
    assert m["energy_J"] == 0.0
