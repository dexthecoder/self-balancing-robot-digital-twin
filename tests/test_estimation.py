"""İP3 sensör ve durum kestirimi testleri."""

import numpy as np
import pytest

from sbr.controllers import LQRController
from sbr.dynamics import state_derivative
from sbr.estimation import ComplementaryFilter, KalmanFilter
from sbr.params import RobotParams
from sbr.scenarios import make_scenario
from sbr.sensors import SensorSpec, SensorSuite, accel_tilt, imu_specific_force
from sbr.simulator import simulate

P = RobotParams()
DT = 5e-3


def test_static_accelerometer_gives_tilt():
    for th in (-0.3, 0.0, 0.2):
        s = np.array([0.0, th, 0.0, 0.0])
        f_x, f_z = imu_specific_force(s, np.zeros(4), 0.0, 0.1, P.g)
        assert accel_tilt(f_x, f_z) == pytest.approx(th, abs=1e-12)


def test_accelerometer_sees_linear_acceleration():
    """Yatay ivme ivmeölçer açısını bozar: θ_acc ≈ θ − ẍ/g."""
    s = np.zeros(4)
    sd = np.array([0.0, 0.0, 1.0, 0.0])  # ẍ = 1 m/s²
    f_x, f_z = imu_specific_force(s, sd, 0.0, 0.1, P.g)
    assert accel_tilt(f_x, f_z) == pytest.approx(-np.arctan(1.0 / P.g), abs=1e-9)


def test_encoder_quantization():
    spec = SensorSpec(gyro_noise=0, gyro_bias=0, acc_noise=0)
    y = SensorSuite(spec).measure(np.array([0.01, 0.0, 0, 0]), np.zeros(4), 0.0, P, np.random.default_rng(0))
    res = spec.enc_resolution
    assert y[3] <= 0.01 / P.r and 0.01 / P.r - y[3] < res
    assert y[3] / res == pytest.approx(round(y[3] / res))


def _run(est, delay_ms):
    sc = make_scenario("D6", delay_ms=delay_ms, noise_scale=0.0, t_end=6.0)
    return simulate(LQRController(P, DT), sc, estimator=est, sensors=SensorSuite())


def _theta_rmse_deg(res):
    ci = res.ctrl_idx
    return np.degrees(np.sqrt(np.mean((res.s_meas[ci, 1] - res.s[ci, 1]) ** 2)))


def test_kalman_estimates_gyro_bias():
    kf = KalmanFilter(P, DT)
    res = _run(kf, 0.0)
    assert not res.fallen
    assert kf.bias_estimate == pytest.approx(SensorSpec().gyro_bias, rel=0.2)


def test_kalman_beats_complementary_filter_without_delay():
    r_cf = _run(ComplementaryFilter(P, DT), 0.0)
    r_kf = _run(KalmanFilter(P, DT), 0.0)
    assert _theta_rmse_deg(r_kf) < _theta_rmse_deg(r_cf)


def test_delay_compensation_restores_performance():
    res = _run(KalmanFilter(P, DT, delay_comp=0.02), 20.0)
    assert not res.fallen
    assert _theta_rmse_deg(res) < 1.0
    th_late = np.degrees(res.s[res.t > 4.5, 1])
    assert np.ptp(th_late) < 1.0  # kalıcı salınım yok


def test_model_based_filter_with_unmodeled_delay_fails():
    """Bilinen başarısızlık: ivmeölçer modelli KF gecikmeyi bilmezse robot düşer."""
    assert _run(KalmanFilter(P, DT), 20.0).fallen


def test_ekf_matches_kf_near_upright():
    r_kf = _run(KalmanFilter(P, DT), 0.0)
    r_ekf = _run(KalmanFilter(P, DT, nonlinear=True), 0.0)
    assert abs(_theta_rmse_deg(r_kf) - _theta_rmse_deg(r_ekf)) < 0.1


def test_sensor_path_requires_estimator():
    with pytest.raises(ValueError):
        simulate(LQRController(P, DT), make_scenario("D1"), sensors=SensorSuite())


def test_kalman_measurement_matrix_matches_nonlinear_model():
    """Doğrusal a_x satırı, doğrusal olmayan ivmeölçer modelinin Jacobian'ına eşit olmalı."""
    kf = KalmanFilter(P, DT)
    h = kf.spec.imu_height
    eps = 1e-6
    J = np.zeros(4)
    for i in range(4):
        d = np.zeros(4)
        d[i] = eps
        fp = imu_specific_force(d, state_derivative(d, 0.0, P), 0.0, h, P.g)[0]
        fm = imu_specific_force(-d, state_derivative(-d, 0.0, P), 0.0, h, P.g)[0]
        J[i] = (fp - fm) / (2 * eps)
    assert np.allclose(kf.H[0, :4], J, atol=1e-5)
