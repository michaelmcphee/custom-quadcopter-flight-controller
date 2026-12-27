"""Motor mixer: total thrust and body torques to four motor thrusts, and back.

SI units. Body frame: x forward, y left, z up.

The allocation is a 4x4 linear map, so without limits it is just a matrix inverse.
When a motor would pass its limit, something has to give. Tilt is what keeps the drone in the air
and yaw is the weakest axis, so the order of sacrifice is: yaw, then total thrust, then roll and pitch.
"""
import numpy as np

from control.params import QuadParams


class Mixer:
    def __init__(self, p: QuadParams):
        xy = np.array(p.rotor_xy)
        self.thrust_max = p.thrust_max
        # wrench [T, Mx, My, Mz] = matrix @ motor thrusts, from r x F with F along +z
        self.matrix = np.vstack([np.ones(4), xy[:, 1], -xy[:, 0], p.torque_per_thrust * np.array(p.yaw_sign)])
        self.inverse = np.linalg.inv(self.matrix)

    def mix(self, thrust: float, torque: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Return (motor thrusts within limits, wrench those thrusts really produce)."""
        tilt = self.inverse[:, 1] * torque[0] + self.inverse[:, 2] * torque[1]
        yaw = self.inverse[:, 3] * torque[2]

        spread = np.ptp(tilt)
        if spread > self.thrust_max:
            tilt = tilt * (self.thrust_max / spread)

        # Largest yaw fraction that keeps max - min within the motor range.
        fraction = 1.0
        for i in range(4):
            for j in range(4):
                dy = yaw[i] - yaw[j]
                if dy > 0:
                    fraction = min(fraction, (self.thrust_max - (tilt[i] - tilt[j])) / dy)
        offsets = tilt + max(fraction, 0.0) * yaw

        # Shift total thrust until every motor fits.
        base = np.clip(thrust / 4, -offsets.min(), self.thrust_max - offsets.max())
        motors = np.clip(base + offsets, 0.0, self.thrust_max)
        return motors, self.matrix @ motors
