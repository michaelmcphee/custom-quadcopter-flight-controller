"""Simulated IMU, range sensor and optical flow, built from the true state.

SI units and radians. World frame: x forward, y left, z up. The floor is flat, at z = 0.

Simplifications: all sensors sit at the centre of mass, the IMU is read at the controller rate, and
noise is white. Real vibration is concentrated near the propeller frequency. Biases are constant in a flight.
There is no compass and no position sensor, so nothing here measures yaw, x or y directly.
"""
from dataclasses import replace

import mujoco
import numpy as np

from control.ekf import START_ANGLE, START_POS, START_VEL, rotate
from control.measurement import Measurement
from control.params import GRAVITY, OWN_SENSORS, SensorParams
from control.pid import RATE_HZ, State

IDEAL = replace(OWN_SENSORS, gyro_noise=0, gyro_bias=0, accel_noise=0, accel_bias=0, range_noise=0, flow_noise=0)


def rough_start(true: State, seed: int) -> State:
    """What an estimator is told at the start: wrong by about as much as the EKF assumes it might be."""
    noise = np.random.default_rng([seed, 3]).normal(size=(3, 3))
    return State(true.pos + START_POS * noise[0], true.vel + START_VEL * noise[1],
                 rotate(true.quat, START_ANGLE * noise[2]), true.omega.copy())


class Sensors:
    """Call `read` once per controller step, after `mj_forward`. Same seed, same noise, whatever is flown."""

    def __init__(self, params: SensorParams = OWN_SENSORS, seed: int = 0):
        self.p = params
        self.rng = np.random.default_rng([seed, 2])  # stream 1 is the wind
        self.gyro_bias = params.gyro_bias * self.rng.normal(size=3)
        self.accel_bias = params.accel_bias * self.rng.normal(size=3)
        self.step = 0
        self.angle = np.zeros(2)  # rad the view has moved since the last flow reading
        self.flow_ok = True

    def read(self, data: mujoco.MjData) -> Measurement:
        """For the free-floating drone, whose state is qpos = [position, quaternion]."""
        rot = np.zeros(9)
        mujoco.mju_quat2Mat(rot, data.qpos[3:7])
        return self.measure(data.qpos[2], rot.reshape(3, 3), data.qvel[:3], data.qvel[3:6], data.qacc[:3])

    def measure(self, height, body_to_world, vel, omega, accel) -> Measurement:
        """`vel` and `accel` in the world frame, `omega` in the body frame."""
        p, rot = self.p, body_to_world
        # Always draw everything, so the noise does not depend on where the drone is.
        noise = self.rng.normal(size=9)
        force = rot.T @ (np.asarray(accel) + [0, 0, GRAVITY])
        out = Measurement(omega + self.gyro_bias + p.gyro_noise * noise[:3],
                          force + self.accel_bias + p.accel_noise * noise[3:6])

        up = rot[2, 2]  # cosine of the tilt
        # The flow sensor adds up motion between readings, so this does too.
        if up > 0.1 and height / up > p.flow_min_height:
            v = rot.T @ vel
            self.angle += np.array([v[0] * up / height - omega[1], v[1] * up / height + omega[0]]) / RATE_HZ
        else:
            self.flow_ok = False

        self.step += 1
        if self._due(p.flow_hz):
            counts = np.round(p.flow_counts_per_rad * self.angle + p.flow_noise * noise[6:8])
            if self.flow_ok and np.abs(counts).max() < p.flow_max:
                out.flow = counts
            self.angle, self.flow_ok = np.zeros(2), True
        if self._due(p.range_hz) and up > 0.1:
            distance = height / np.cos(max(np.arccos(min(up, 1.0)) - p.range_half_cone, 0.0))
            if p.range_min <= distance < p.range_max:  # the real distance, so noise cannot fake a reading
                out.range = float(p.range_step * np.round((distance + p.range_noise * noise[8]) / p.range_step))
        return out

    def _due(self, hz: int) -> bool:
        """True `hz` times per second. If hz does not divide 500, the gaps alternate."""
        return self.step * hz // RATE_HZ > (self.step - 1) * hz // RATE_HZ
