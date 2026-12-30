"""Error-state extended Kalman filter. Turns IMU, range and flow readings into a State for a controller.

No simulator code here, and no matrix inverse, so it can be ported to C.
SI units and radians. World frame: x forward, y left, z up, with a flat floor at z = 0.
Quaternions are [w, x, y, z], body to world.

Estimate:  position p, velocity v (world), attitude q, gyro bias bg, accelerometer bias ba
Inputs:    gyro and accelerometer at 500 Hz. They drive the model, so no mass or thrust is needed.
               p' = v
               v' = R (accel - ba) - g
               q' = q * (gyro - bg)
Readings:  range and flow at 50 Hz (flow is two numbers)

Why "error state": attitude has 3 degrees of freedom but a quaternion has 4 numbers. So the filter keeps
the quaternion on the side and only tracks the uncertainty of a small rotation error, 3 numbers:
    error = [dp, dv, dtheta, dbg, dba], 15 numbers, with R_true = R * exp(dtheta), dtheta in the body frame.
After each reading the correction is folded into the estimate and the error is zero again.

What it cannot know: no reading changes if the drone starts somewhere else on the floor or faces another
way. So x, y and yaw drift, and their uncertainty grows without limit. In steady hover a tilt error also
looks exactly like an accelerometer bias, because both add the same sideways acceleration.

Biases are modelled as constant. On a real drone they wander with temperature, so milestone 5 needs a
small random walk on them, or the filter slowly stops listening.
"""
import numpy as np

from control.measurement import Measurement
from control.params import GRAVITY, OWN_SENSORS, SensorParams
from control.pid import DT, RATE_HZ, State

P, V, ANGLE, GYRO_BIAS, ACCEL_BIAS = (slice(i, i + 3) for i in range(0, 15, 3))
N = 15
UP = np.array([0.0, 0.0, 1.0])

# How well the state is known at the start, standard deviations.
START_POS = 0.005  # m. ESTIMATE: the drone starts at a known height. Where it starts defines x = y = 0.
START_VEL = 0.01  # m/s, same as the Bitcraze firmware (stdDevInitialVelocity)
START_ANGLE = 0.01  # rad, same as the Bitcraze firmware (stdDevInitialAttitude)
GATE = 5.0  # throw away a reading this many standard deviations from the prediction


def skew(a: np.ndarray) -> np.ndarray:
    """skew(a) @ b is the cross product a x b."""
    return np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])


def rotate(q: np.ndarray, turn: np.ndarray) -> np.ndarray:
    """q * exp(turn): turn the body by a rotation vector given in the body frame."""
    angle = np.sqrt(turn @ turn)
    s = 0.5 if angle < 1e-9 else np.sin(angle / 2) / angle
    (w, x, y, z), (a, b, c, d) = q, (np.cos(angle / 2), *(s * turn))
    out = np.array([w * a - x * b - y * c - z * d, w * b + x * a + y * d - z * c,
                    w * c - x * d + y * a + z * b, w * d + x * c - y * b + z * a])
    return out / np.sqrt(out @ out)


def matrix(q: np.ndarray) -> np.ndarray:
    """Body to world rotation matrix."""
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


class EKF:
    def __init__(self, sensors: SensorParams = OWN_SENSORS):
        self.s = s = sensors
        # Rounding to steps of size d adds a variance of d^2 / 12.
        self.flow_var = s.flow_noise**2 + 1 / 12
        self.range_var = s.range_noise**2 + s.range_step**2 / 12
        # Noise added to the error in one step. Position gets its share through velocity.
        self.process = np.zeros(N)
        self.process[V] = (s.accel_noise * DT) ** 2
        self.process[ANGLE] = (s.gyro_noise * DT) ** 2
        self.flow_steps = RATE_HZ // s.flow_hz

    def start(self, state: State):
        """Call before takeoff, with what is known about the state then. Biases start at zero."""
        self.pos, self.vel, self.quat = state.pos.copy(), state.vel.copy(), state.quat.copy()
        self.rot = matrix(self.quat)
        self.gyro_bias, self.accel_bias = np.zeros(3), np.zeros(3)
        std = np.repeat([START_POS, START_VEL, START_ANGLE, self.s.gyro_bias, self.s.accel_bias], 3)
        self.cov = np.diag(std**2)
        self.last = None  # IMU reading of the previous step
        self.gyros = np.zeros((self.flow_steps, 3))  # the last few, to match the time a flow reading covers
        self.rejected = 0

    def update(self, m: Measurement) -> State:
        """Call at RATE_HZ with every new measurement."""
        if self.last is None:
            self.gyros[:] = m.gyro
        else:
            # The mean of two readings follows the motion between them better than either one.
            self.predict((self.last[0] + m.gyro) / 2, (self.last[1] + m.accel) / 2)
        self.last = m.gyro, m.accel
        self.gyros = np.vstack([self.gyros[1:], m.gyro])

        if m.range is not None:
            expected, slope = self.range_model()
            self._correct(m.range - expected, slope, self.range_var)
        if m.flow is not None:
            for axis in (0, 1):  # one number at a time, so there is no matrix to invert
                expected, slope = self.flow_model(axis)
                self._correct(m.flow[axis] - expected, slope, self.flow_var)
        return State(self.pos.copy(), self.vel.copy(), self.quat.copy(), m.gyro - self.gyro_bias)

    def predict(self, gyro: np.ndarray, accel: np.ndarray):
        """Move the estimate and its uncertainty one step ahead."""
        omega, force = gyro - self.gyro_bias, accel - self.accel_bias
        f = self.transition(omega, force)
        self.cov = f @ self.cov @ f.T
        self.cov[np.diag_indices(N)] += self.process

        world = self.rot @ force - GRAVITY * UP
        self.pos = self.pos + self.vel * DT + world * DT**2 / 2
        self.vel = self.vel + world * DT
        self.quat = rotate(self.quat, omega * DT)
        self.rot = matrix(self.quat)

    def transition(self, omega: np.ndarray, force: np.ndarray) -> np.ndarray:
        """Jacobian of one predict step: how an error now becomes an error one step later."""
        f = np.eye(N)
        accel_by_angle = -self.rot @ skew(force)
        f[P, V] = np.eye(3) * DT
        f[P, ANGLE], f[V, ANGLE] = accel_by_angle * DT**2 / 2, accel_by_angle * DT
        f[P, ACCEL_BIAS], f[V, ACCEL_BIAS] = -self.rot * DT**2 / 2, -self.rot * DT
        f[ANGLE, ANGLE] = matrix(rotate(np.array([1.0, 0, 0, 0]), -omega * DT))
        f[ANGLE, GYRO_BIAS] = -np.eye(3) * DT
        return f

    def range_model(self) -> tuple[float, np.ndarray]:
        """Expected range reading and its slope with respect to the error state."""
        up = self.rot[2, 2]  # cosine of the tilt
        tilt = np.arccos(min(up, 1.0))
        off = max(tilt - self.s.range_half_cone, 0.0)  # the sensor sees the nearest point in its cone
        slope = np.zeros(N)
        slope[2] = 1 / np.cos(off)
        if off > 0:
            by_up = -self.pos[2] * np.sin(off) / np.cos(off) ** 2 / np.sin(tilt)
            slope[ANGLE] = by_up * self._up_by_angle()
        return self.pos[2] / np.cos(off), slope

    def flow_model(self, axis: int) -> tuple[float, np.ndarray]:
        """Expected flow counts along body x (0) or y (1), and the slope with respect to the error state."""
        height = max(self.pos[2], self.s.flow_min_height)  # avoids dividing by zero
        up = self.rot[2, 2]
        vel = self.rot.T @ self.vel  # body frame
        omega = self.gyros.mean(0) - self.gyro_bias
        turn_axis, sign = (1, -1) if axis == 0 else (0, 1)  # pitching up looks like moving forward
        counts = self.s.flow_counts_per_rad / self.s.flow_hz

        slope = np.zeros(N)
        slope[V] = self.rot[:, axis] * up / height
        slope[ANGLE] = skew(vel)[axis] * up / height + vel[axis] / height * self._up_by_angle()
        slope[GYRO_BIAS][turn_axis] = -sign
        if self.pos[2] > self.s.flow_min_height:
            slope[2] = -vel[axis] * up / height**2
        return counts * (vel[axis] * up / height + sign * omega[turn_axis]), counts * slope

    def _up_by_angle(self) -> np.ndarray:
        """Slope of rot[2, 2] with respect to the angle error."""
        return -self.rot[2] @ skew(UP)

    def _correct(self, surprise: float, slope: np.ndarray, noise_var: float):
        """Kalman update for one number. The gain weighs our uncertainty against the sensor's."""
        spread = self.cov @ slope
        var = slope @ spread + noise_var
        if surprise**2 > GATE**2 * var:
            self.rejected += 1
            return
        self.cov = self.cov - np.outer(spread, spread) / var
        self.cov = (self.cov + self.cov.T) / 2  # keeps rounding from making it lopsided
        self.apply(spread / var * surprise)

    def apply(self, error: np.ndarray):
        """Fold an error into the estimate. The turn is tiny, so the covariance is not rotated with it."""
        self.pos = self.pos + error[P]
        self.vel = self.vel + error[V]
        self.quat = rotate(self.quat, error[ANGLE])
        self.rot = matrix(self.quat)
        self.gyro_bias = self.gyro_bias + error[GYRO_BIAS]
        self.accel_bias = self.accel_bias + error[ACCEL_BIAS]
