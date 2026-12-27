"""Reference paths. No simulator code here, so the same path can be flown on the real drone.

SI units and radians. World frame: x forward, y left, z up.
"""
import numpy as np

from control.pid import Reference

LAP = 8.0  # s
SIZE = np.array([1.0, 0.5, 0.2])  # m, half extent in x, y, z
CENTRE = np.array([0.0, 0.0, 1.0])  # m
HOLD = 4.0  # s, hover first so the controller can learn the steady wind
RAMP = 2.0  # s, time to reach full speed
CYCLES = np.array([1, 2, 1])  # per lap. y runs twice as fast as x, which draws the eight.


def figure_eight(t: float) -> Reference:
    """Figure eight that starts from rest. Position, velocity and acceleration are all continuous.

    The phase speeds up smoothly from 0 to full speed, so the path has no step in it.
    """
    w = 2 * np.pi / LAP
    u = np.clip((t - HOLD) / RAMP, 0, 1)
    # Phase rate is w * smoothstep(u). The phase is its integral.
    phase = w * RAMP * (u**3 - u**4 / 2) + w * max(t - HOLD - RAMP, 0)
    rate = w * (3 * u**2 - 2 * u**3)
    rate_dot = w * 6 * u * (1 - u) / RAMP
    angle = CYCLES * phase
    slope, curve = SIZE * CYCLES * np.cos(angle), -SIZE * CYCLES**2 * np.sin(angle)
    return Reference(CENTRE + SIZE * np.sin(angle), vel=slope * rate, accel=curve * rate**2 + slope * rate_dot)


def without_feedforward(path):
    """The same path with position only, which is the simplest baseline."""
    return lambda t: Reference(path(t).pos, path(t).yaw)
