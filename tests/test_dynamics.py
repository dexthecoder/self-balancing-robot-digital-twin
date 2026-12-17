"""İP1 dinamik model doğrulama testleri."""

import numpy as np
import pytest

from sbr.dynamics import (
    discretize,
    linearize,
    max_holdable_slope,
    mechanical_energy,
    numerical_linearization,
    rk4_step,
    slope_equilibrium,
    state_derivative,
    steady_velocity_trim,
)
from sbr.params import RobotParams

P = RobotParams()
FRICTIONLESS = P.replace(b_m=0.0, b_r=0.0, c_r=0.0)


def test_upright_is_equilibrium():
    assert np.allclose(state_derivative(np.zeros(4), 0.0, P), 0.0)


@pytest.mark.parametrize("alpha", [0.0, np.radians(8.0)])
def test_energy_is_conserved_without_friction_and_input(alpha):
    """Sürtünmesiz ve girişsiz sistemde T + V korunmalı (türetmenin kontrolü)."""
    s = np.array([0.0, 0.4, 0.1, -0.5])
    E0 = mechanical_energy(s, FRICTIONLESS, alpha)
    dt = 1e-4
    for _ in range(int(1.0 / dt)):
        s = rk4_step(s, 0.0, FRICTIONLESS, dt, alpha=alpha)
    assert abs(mechanical_energy(s, FRICTIONLESS, alpha) - E0) < 1e-7 * max(1.0, abs(E0))


def test_power_balance_with_torque():
    """dE/dt = τ·ω_rel (sürtünmesiz): motor gücü mekanik enerjiye eşit olmalı."""
    s = np.array([0.0, 0.1, 0.2, 0.3])
    tau = 0.2
    eps = 1e-6
    sd = state_derivative(s, tau, FRICTIONLESS)
    dE = (
        mechanical_energy(s + eps * sd, FRICTIONLESS) - mechanical_energy(s - eps * sd, FRICTIONLESS)
    ) / (2 * eps)
    w_rel = s[2] / P.r - s[3]
    assert dE == pytest.approx(tau * w_rel, rel=1e-6)


def test_analytic_linearization_matches_numerical():
    A, B = linearize(P)
    An, Bn = numerical_linearization(P)
    assert np.allclose(A, An, atol=1e-6)
    assert np.allclose(B, Bn, atol=1e-6)


def test_open_loop_is_unstable():
    A, _ = linearize(P)
    eig = np.linalg.eigvals(A)
    assert np.max(eig.real) > 1.0  # ters sarkaç: gerçek, pozitif kutup


def test_system_is_controllable():
    A, B = linearize(P)
    C = np.hstack([np.linalg.matrix_power(A, k) @ B for k in range(4)])
    assert np.linalg.matrix_rank(C) == 4


def test_discretize_matches_euler_for_small_dt():
    A, B = linearize(P)
    Ad, Bd = discretize(A, B, 1e-5)
    # Fark O(dt²) mertebesinde olmalı
    assert np.allclose(Ad, np.eye(4) + A * 1e-5, atol=1e-6)
    assert np.allclose(Bd, B * 1e-5, atol=1e-6)


def test_slope_equilibrium_is_a_fixed_point():
    alpha = np.radians(5.0)
    th, tau = slope_equilibrium(P, alpha)
    sd = state_derivative(np.array([0.0, th, 0.0, 0.0]), tau, P, alpha=alpha)
    assert np.allclose(sd, 0.0, atol=1e-12)
    assert th > 0 and tau > 0  # yokuş yukarı: öne eğilip ileri tork


def test_too_steep_slope_raises():
    weak = P.replace(tau_max=0.1)  # zayıf motor: tork sınırı belirleyici olur
    a_max = max_holdable_slope(weak)
    assert a_max < np.radians(30)
    slope_equilibrium(weak, a_max - 0.01)
    with pytest.raises(ValueError):
        slope_equilibrium(weak, a_max + 0.01)


def test_steady_velocity_trim_is_a_fixed_point():
    v = 0.4
    th, tau = steady_velocity_trim(P, v)
    sd = state_derivative(np.array([0.0, th, v, 0.0]), tau, P)
    assert np.allclose(sd[2:], 0.0, atol=1e-12)


def test_payload_moves_center_of_mass():
    p2 = P.with_payload(0.5, 0.20)
    assert p2.M == pytest.approx(1.7)
    assert P.l < p2.l < 0.20
    assert p2.J_b > P.J_b
