import numpy as np
import pytest

from control.mixer import Mixer
from control.params import CRAZYFLIE as P

HOVER = 4 * P.hover_thrust


def test_exact_inside_limits():
    wrench = np.array([HOVER, 1e-3, -8e-4, 1e-4])
    motors, achieved = Mixer(P).mix(wrench[0], wrench[1:])
    assert np.allclose(achieved, wrench)
    assert motors.min() > 0 and motors.max() < P.thrust_max


def test_matches_bitcraze_force_torque_mixer():
    """Same formula as powerDistributionForceTorque in the firmware, motor by motor."""
    t, r, p, y = HOVER, 1e-3, 5e-4, 1e-4
    lever = 0.707106781 * P.arm
    a, b, c, d = t / 4, 0.25 * r / lever, 0.25 * p / lever, 0.25 * y / P.torque_per_thrust
    assert np.allclose(Mixer(P).mix(t, np.array([r, p, y]))[0], [a - b - c - d, a - b + c + d, a + b + c - d, a + b - c + d])


def test_yaw_is_given_up_before_roll():
    _, w = Mixer(P).mix(HOVER, np.array([4e-3, 0, 5e-3]))
    assert w[1] == pytest.approx(4e-3)
    assert 0 <= w[3] < 5e-3


def test_thrust_is_given_up_before_roll_at_full_throttle():
    _, w = Mixer(P).mix(4 * P.thrust_max, np.array([2e-3, 0, 0]))
    assert w[1] == pytest.approx(2e-3)
    assert w[0] < 4 * P.thrust_max


def test_random_commands_respect_limits_and_never_flip_a_torque():
    rng = np.random.default_rng(0)
    mixer = Mixer(P)
    for _ in range(2000):
        thrust, torque = rng.uniform(-0.2, 1.0), rng.normal(0, [0.01, 0.01, 0.003])
        motors, w = mixer.mix(thrust, torque)
        assert motors.min() >= 0 and motors.max() <= P.thrust_max
        assert np.all(w[1:] * torque >= -1e-12)
        assert np.all(np.abs(w[1:]) <= np.abs(torque) + 1e-12)
