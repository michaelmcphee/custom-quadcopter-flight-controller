"""What the drone can measure. The only input an estimator gets. No simulator code here.

SI units and radians. Body frame: x forward, y left, z up.
"""
from dataclasses import dataclass

import numpy as np


@dataclass
class Measurement:
    gyro: np.ndarray  # rad/s, body rates
    # m/s^2, body frame. Everything except gravity, so it reads +9.81 on z at rest and 0 in free fall.
    accel: np.ndarray
    range: float | None = None  # m, distance to the floor along body -z. None when there is no new reading.
    # Counts since the last reading, x and y. None when there is no new reading. With d the distance to
    # the floor along body z: flow_x ~ v_x / d - omega_y, flow_y ~ v_y / d + omega_x, v in the body frame.
    flow: np.ndarray | None = None
