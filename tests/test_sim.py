"""İP2 testleri: aktüatör, sensörler, olaylar, senaryolar ve simülatör."""

from dataclasses import replace

import numpy as np
import pytest

from sbr.model import DEFAULT_PARAMS, GROUNDS, TH, WIPModel, upright_state
from sbr.sim import (
    ActuatorConfig,
    BaselineLQR,
    MotionProfile,
    MotorDrive,
    Push,
    Scenario,
    SensorConfig,
    SetGround,
    SetPayload,
    SWEEPS,
    ZeroController,
    disturbance_at,
    make_scenario,
    settling_time,
    simulate,
)
from sbr.sim.sensors import SensorSuite

M = DEFAULT_PARAMS.motor


# ------------------------------------------------------------- aktüatör
def test_motor_current_limit_at_standstill():
    tau, V, i = MotorDrive(M).apply(np.array([10.0, -10.0]), np.zeros(2))
    np.testing.assert_allclose(tau, [M.torque_max, -M.torque_max])
    np.testing.assert_allclose(np.abs(i), M.i_max)


def test_motor_back_emf_reduces_available_torque():
    drive = MotorDrive(M)
    _, hi0 = drive.available_torque(0.0)
    _, hi_fast = drive.available_torque(0.9 * M.no_load_speed)
    _, hi_free = drive.available_torque(M.no_load_speed)
    assert hi0 > hi_fast > 0.0
    assert hi_free == pytest.approx(0.0, abs=1e-9)


def test_motor_passes_small_commands_unchanged():
    tau, _, _ = MotorDrive(M).apply(np.array([0.1, -0.05]), np.array([2.0, -3.0]))
    np.testing.assert_allclose(tau, [0.1, -0.05])


def test_ideal_actuator_uses_torque_limit():
    drive = MotorDrive(M, ActuatorConfig(model="ideal", torque_limit=0.2))
    tau, _, _ = drive.apply(np.array([1.0, -1.0]), np.array([100.0, 100.0]))
    np.testing.assert_allclose(tau, [0.2, -0.2])


# -------------------------------------------------------------- sensörler
def _suite(cfg, n=100):
    model = WIPModel(DEFAULT_PARAMS)
    return SensorSuite(cfg, model, 1e-3, n, np.random.default_rng(0)), model


def test_accelerometer_measures_gravity_tilt_at_rest():
    cfg = SensorConfig(gyro_noise=0, accel_noise=0, encoder_cpr=0)
    suite, model = _suite(cfg)
    th = 0.2
    x = upright_state(th)
    sig = suite.true_signals(x, np.zeros(3), 0.0)
    g = DEFAULT_PARAMS.g
    assert sig[2] == pytest.approx(-g * np.sin(th))
    assert sig[3] == pytest.approx(g * np.cos(th))
    assert np.arctan2(-sig[2], sig[3]) == pytest.approx(th)


def test_sensor_delay_returns_old_sample():
    cfg = SensorConfig(imu_delay=0.010, encoder_delay=0.0, gyro_noise=0, accel_noise=0,
                       encoder_cpr=0)
    suite, _ = _suite(cfg)
    for k in range(50):
        x = upright_state(theta_dot=float(k))
        suite.record(x, np.zeros(3), 0.0)
    meas = suite.sample(0.049)
    assert meas.gyro[0] == pytest.approx(39.0)   # 10 adım önce
    assert meas.state[4] == pytest.approx(39.0)  # durum gecikmesi = max(imu, enc)


def test_encoder_quantization():
    cfg = SensorConfig(gyro_noise=0, accel_noise=0)
    suite, _ = _suite(cfg)
    suite.record(upright_state(s=0.0123), np.zeros(3), 0.0)
    enc = suite.sample(0.0).encoders
    res = 2 * np.pi / M.encoder_cpr
    np.testing.assert_allclose(np.round(enc / res), enc / res, atol=1e-9)
    assert abs(enc[0] - 0.0123 / DEFAULT_PARAMS.r) < res


# ------------------------------------------------------- olaylar, profil
def test_disturbance_sum_and_window():
    srcs = [Push(1.0, 10.0, 0.1, 0.2), Push(1.05, 5.0, 0.1, 0.1)]
    assert disturbance_at(0.99, srcs).push_force == 0.0
    d = disturbance_at(1.06, srcs)
    assert d.push_force == 15.0
    assert d.push_height == pytest.approx((10 * 0.2 + 5 * 0.1) / 15)
    assert disturbance_at(1.10, srcs).push_force == 5.0


def test_motion_profile_reaches_targets():
    prof = MotionProfile([("wait", 0.5), ("move", 1.2, 0.4, 0.5), ("turn", np.pi / 2, 1.0, 2.0)])
    end = prof(prof.duration)
    assert end.s == pytest.approx(1.2, abs=1e-3)
    assert end.psi == pytest.approx(np.pi / 2, abs=1e-3)
    assert max(prof.v) <= 0.4 + 1e-9
    assert prof(0.25).v == 0.0


def test_settling_time():
    t = np.linspace(0, 5, 501)
    err = np.exp(-t)
    assert settling_time(t, err, 0.1) == pytest.approx(np.log(10), abs=0.02)
    assert np.isnan(settling_time(t, np.ones_like(t), 0.1))


# ----------------------------------------------------------- simülatör
def test_open_loop_falls():
    res = simulate(make_scenario("ACIK"), ZeroController())
    assert res.fell
    assert 0.2 < res.fall_time < 1.0


def test_open_loop_sim_matches_model_without_actuation():
    """Simülatörün RK4 entegrasyonu, doğrudan model entegrasyonuyla aynı olmalı."""
    from scipy.integrate import solve_ivp

    sc = Scenario("tmp", duration=0.3, x0={"theta": 0.05}, ground="parke")
    res = simulate(sc, ZeroController())
    model = WIPModel(DEFAULT_PARAMS, GROUNDS["parke"])
    ref = solve_ivp(lambda t, x: model.derivative(x, np.zeros(2)), (0, res.t[-1]),
                    sc.initial_state(), rtol=1e-10, atol=1e-12)
    assert res["x"][-1, TH] == pytest.approx(ref.y[TH, -1], rel=1e-5)


def test_baseline_balances_d1():
    res = simulate(make_scenario("D1", theta0_deg=10), BaselineLQR(DEFAULT_PARAMS))
    m = res.metrics()
    assert not res.fell
    assert m["yerlesme_s"] < 2.0
    assert abs(res["x"][-1, TH]) < np.radians(0.5)


def test_simulation_is_reproducible_with_seed():
    sc = make_scenario("D6", delay_ms=5)
    a = simulate(sc, BaselineLQR(DEFAULT_PARAMS))
    b = simulate(sc, BaselineLQR(DEFAULT_PARAMS))
    np.testing.assert_array_equal(a["x"], b["x"])
    c = simulate(replace(sc, seed=1), BaselineLQR(DEFAULT_PARAMS))
    assert not np.array_equal(a["x"], c["x"])


def test_payload_event_changes_mass_and_restores():
    sc = Scenario("yuk", duration=2.0, events=[SetPayload(0.5, 1.0, 0.2), SetPayload(1.5, 0.0)])
    res = simulate(sc, BaselineLQR(DEFAULT_PARAMS))
    m_b = res["m_b"]
    t = res.t
    assert m_b[t < 0.5].max() == pytest.approx(DEFAULT_PARAMS.m_b)
    assert m_b[(t > 0.6) & (t < 1.4)].min() == pytest.approx(DEFAULT_PARAMS.m_b + 1.0)
    assert m_b[-1] == pytest.approx(DEFAULT_PARAMS.m_b)


def test_slip_is_detected_on_ice():
    sc = Scenario("buz", duration=1.0, x0={"theta": np.radians(12)}, ground="buz")
    res = simulate(sc, BaselineLQR(DEFAULT_PARAMS))
    assert res.metrics()["kayma_suresi_s"] > 0.0
    sc2 = replace(sc, ground="beton", events=[SetGround(0.0, "beton")])
    assert simulate(sc2, BaselineLQR(DEFAULT_PARAMS)).metrics()["kayma_orani_max"] < \
        res.metrics()["kayma_orani_max"]


def test_actuator_delay_shifts_response():
    base = make_scenario("D1", theta0_deg=5, duration=0.5)
    fast = simulate(base, BaselineLQR(DEFAULT_PARAMS))
    slow = simulate(replace(base, actuator=ActuatorConfig(delay=0.02)),
                    BaselineLQR(DEFAULT_PARAMS))
    k = np.searchsorted(fast.t, 0.01)
    assert np.all(slow["tau"][:k] == 0.0)
    assert np.any(fast["tau"][:k] != 0.0)


@pytest.mark.parametrize("name", ["D1", "D2", "D3", "D4", "D5", "D6"])
def test_default_scenarios_run_without_falling(name):
    res = simulate(make_scenario(name), BaselineLQR(DEFAULT_PARAMS))
    assert not res.fell, name
    m = res.metrics()
    assert np.isfinite(m["enerji_elek_J"]) and m["enerji_elek_J"] > 0


def test_sweeps_reference_valid_parameters():
    import inspect

    from sbr.sim import SCENARIOS

    for name, (param, values) in SWEEPS.items():
        assert param in inspect.signature(SCENARIOS[name]).parameters
        assert len(values) >= 3


def test_large_delay_destabilizes_baseline():
    """D6'nın amacı: gecikme arttıkça aynı kontrolcü kararlılığını yitirir."""
    ok = simulate(make_scenario("D6", delay_ms=0, push=0), BaselineLQR(DEFAULT_PARAMS))
    bad = simulate(make_scenario("D6", delay_ms=40, push=0), BaselineLQR(DEFAULT_PARAMS))
    assert not ok.fell
    assert bad.fell or bad.metrics()["egim_max_deg"] > 5 * ok.metrics()["egim_max_deg"]
