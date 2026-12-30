import numpy as np
import pytest

from control.mixer import Mixer
from control.params import OWN_DRONE as P

HOVER = 4 * P.hover_thrust
# Largest torque of each kind with nothing else asked for: two motors full, two off.
ROLL_MAX = 2 * P.thrust_max * P.arm / np.sqrt(2)
YAW_MAX = 2 * P.thrust_max * P.torque_per_thrust


def test_exact_inside_limits():
    wrench = np.array([HOVER, 0.13 * ROLL_MAX, -0.1 * ROLL_MAX, 0.06 * YAW_MAX])
    motors, achieved = Mixer(P).mix(wrench[0], wrench[1:])
    assert np.allclose(achieved, wrench)
    assert motors.min() > 0 and motors.max() < P.thrust_max


def test_matches_bitcraze_force_torque_mixer():
    """Same formula as powerDistributionForceTorque in the firmware, motor by motor."""
    t, r, p, y = HOVER, 0.13 * ROLL_MAX, 0.06 * ROLL_MAX, 0.06 * YAW_MAX
    lever = 0.707106781 * P.arm
    a, b, c, d = t / 4, 0.25 * r / lever, 0.25 * p / lever, 0.25 * y / P.torque_per_thrust
    assert np.allclose(Mixer(P).mix(t, np.array([r, p, y]))[0], [a - b - c - d, a - b + c + d, a + b + c - d, a + b - c + d])


def test_yaw_is_given_up_before_roll():
    _, w = Mixer(P).mix(HOVER, np.array([0.5 * ROLL_MAX, 0, 3 * YAW_MAX]))
    assert w[1] == pytest.approx(0.5 * ROLL_MAX)
    assert 0 <= w[3] < YAW_MAX


def test_thrust_is_given_up_before_roll_at_full_throttle():
    _, w = Mixer(P).mix(4 * P.thrust_max, np.array([0.25 * ROLL_MAX, 0, 0]))
    assert w[1] == pytest.approx(0.25 * ROLL_MAX)
    assert w[0] < 4 * P.thrust_max


def test_random_commands_respect_limits_and_never_flip_a_torque():
    rng = np.random.default_rng(0)
    mixer = Mixer(P)
    for _ in range(2000):
        thrust, torque = 4 * P.thrust_max * rng.uniform(-0.4, 2.1), rng.normal(0, [1.3 * ROLL_MAX, 1.3 * ROLL_MAX, 1.8 * YAW_MAX])
        motors, w = mixer.mix(thrust, torque)
        assert motors.min() >= 0 and motors.max() <= P.thrust_max
        assert np.all(w[1:] * torque >= -1e-12)
        assert np.all(np.abs(w[1:]) <= np.abs(torque) + 1e-12)
