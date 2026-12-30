"""Cascaded PID for position and yaw. No simulator code here, so it can be ported to C.

SI units and radians. World frame: x forward, y left, z up. Body rates are in the body frame.
Quaternions are [w, x, y, z], body to world.

Plant, per axis, near hover
    motor:    torque' = (command - torque) / tau
    attitude: angle'' = torque / J
    position: x'' = g * pitch,  y'' = -g * roll,  z'' = thrust / m - g

The loops, inside out
    rate      500 Hz  PID on body rate, output is angular acceleration. D acts on the measured rate.
    attitude  250 Hz  P on angle, output is a rate command
    position   50 Hz  P on position, PI on velocity, output is an acceleration.
                      Altitude sets total thrust, x and y set the tilt.

The motor lag (72 ms) is what limits this drone. With P gains only, the poles of
tau s^3 + s^2 + ... must sum to -1/tau = -14 rad/s, so all three are slow. The rate D term adds
damping that raises that sum, which is why it is needed and not optional.
"""
from dataclasses import dataclass, field

import numpy as np

from control.mixer import Mixer
from control.params import GRAVITY, OWN_DRONE, QuadParams

RATE_HZ, ATTITUDE_EVERY, POSITION_EVERY = 500, 2, 10
DT = 1 / RATE_HZ


@dataclass
class State:
    pos: np.ndarray
    vel: np.ndarray
    quat: np.ndarray
    omega: np.ndarray


@dataclass
class Reference:
    pos: np.ndarray
    yaw: float = 0.0
    vel: np.ndarray = field(default_factory=lambda: np.zeros(3))
    accel: np.ndarray = field(default_factory=lambda: np.zeros(3))


def attitude_gains(tau: float, p: float, wn: float, zeta: float) -> tuple[float, float, float]:
    """Match tau s^3 + (1 + kd) s^2 + kp s + kp ka to tau (s + p)(s^2 + 2 zeta wn s + wn^2).

    Returns ka (attitude P, 1/s), kp (rate P, 1/s), kd (rate D, no unit).
    """
    kd = tau * (p + 2 * zeta * wn) - 1
    kp = tau * (wn**2 + 2 * zeta * wn * p)
    return tau * p * wn**2 / kp, kp, kd


def position_gains(wn: float, zeta: float) -> tuple[float, float]:
    """Match s^2 + kv s + kv kx to s^2 + 2 zeta wn s + wn^2.

    Treats the attitude loop as instant, so wn must stay well below the attitude poles.
    Returns kx (position P, 1/s) and kv (velocity P, 1/s).
    """
    kv = 2 * zeta * wn
    return wn**2 / kv, kv


@dataclass
class Gains:
    """Starting gains from pole placement. Pole speeds are design choices, in rad/s."""
    params: QuadParams = OWN_DRONE
    tilt_poles: tuple[float, float, float] = (26.0, 26.0, 0.8)
    yaw_poles: tuple[float, float, float] = (8.0, 8.0, 0.8)  # slower: yaw torque is about 4 times weaker
    # With tilt poles at 18 and xy at 2.5 the loops interact: damping of the worst mode drops to 0.31.
    xy_poles: tuple[float, float] = (2.2, 1.0)
    z_poles: tuple[float, float] = (3.0, 1.0)
    disturbance_pole: tuple[float, float, float] = (1.0, 1.0, 2.0)  # x, y, z: how fast the integral learns
    rate_integral: float = 1.0  # 1/s, integral gain as a fraction of rate P. Removes motor mismatch.
    d_cutoff: float = 250.0  # rad/s, low-pass on the rate derivative
    tilt_max: float = np.radians(20)  # same limit as the Bitcraze firmware default
    speed_max: float = 1.0  # m/s, same limit as the Bitcraze firmware default

    ka: np.ndarray = field(init=False)
    kp: np.ndarray = field(init=False)
    kd: np.ndarray = field(init=False)
    kx: np.ndarray = field(init=False)
    kv: np.ndarray = field(init=False)

    def __post_init__(self):
        tilt = attitude_gains(self.params.motor_tau, *self.tilt_poles)
        yaw = attitude_gains(self.params.motor_tau, *self.yaw_poles)
        self.ka, self.kp, self.kd = np.array([tilt, tilt, yaw]).T
        xy, z = position_gains(*self.xy_poles), position_gains(*self.z_poles)
        self.kx, self.kv = np.array([xy, xy, z]).T


def euler(q: np.ndarray) -> np.ndarray:
    """Roll, pitch, yaw (rotation order z, y, x) from [w, x, y, z]."""
    w, x, y, z = q
    return np.array([
        np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
        np.arcsin(np.clip(2 * (w * y - z * x), -1, 1)),
        np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)),
    ])


class CascadedPID:
    def __init__(self, params: QuadParams = OWN_DRONE, gains: Gains | None = None):
        self.p = params
        self.g = gains or Gains(params)
        self.mixer = Mixer(params)
        self.inertia = np.array(params.inertia)
        self.reset()

    def reset(self):
        self.tick = 0
        self.vel_integral = np.zeros(3)  # m/s^2
        self.rate_integral = np.zeros(3)  # rad/s^2
        self.last_omega = None
        self.omega_dot = np.zeros(3)
        self.accel_ref = np.zeros(3)
        self.angle_ref = np.zeros(3)
        self.rate_ref = np.zeros(3)
        self.wrench = np.zeros(4)
        self.lacking = np.zeros(4)  # sign of the wrench the motors could not deliver

    def update(self, s: State, ref: Reference) -> np.ndarray:
        """Call at RATE_HZ. Returns the four commanded motor thrusts, N."""
        angles = euler(s.quat)
        if self.tick % POSITION_EVERY == 0:
            self._position(s, ref, angles, DT * POSITION_EVERY)
        if self.tick % ATTITUDE_EVERY == 0:
            error = self.angle_ref - angles
            error[2] = (error[2] + np.pi) % (2 * np.pi) - np.pi
            self.rate_ref = self.g.ka * error
        self.tick += 1
        return self._rate(s, angles, DT)

    def _position(self, s: State, ref: Reference, angles: np.ndarray, dt: float):
        g = self.g
        pole = np.array(g.disturbance_pole)
        speed_ref = np.clip(ref.vel + g.kx * (ref.pos - s.pos), -g.speed_max, g.speed_max)
        error = speed_ref - s.vel
        # PI on velocity, with the setpoint weighted by kv and the measurement by kv + pole.
        # That puts a zero on top of the integrator pole for reference changes, so a step does not
        # charge the integral and cause overshoot. A disturbance still sees the full integral action.
        # Feedforward: with no error and no disturbance, this returns exactly ref.accel.
        accel = ref.accel + g.kv * error - pole * (s.vel - ref.vel) + self.vel_integral

        horizontal_max = GRAVITY * np.tan(g.tilt_max)
        size = np.hypot(*accel[:2])
        tilt_limited = size > horizontal_max
        if tilt_limited:
            accel[:2] *= horizontal_max / size

        # Anti-windup: hold an integrator while anything downstream of it is at its limit.
        hold = np.array([tilt_limited, tilt_limited, self.lacking[0] * error[2] > 0])
        self.vel_integral += np.where(hold, 0.0, pole * g.kv * error * dt)

        self.accel_ref = accel
        c, si = np.cos(ref.yaw), np.sin(ref.yaw)
        # Divide by g alone, not by g + accel[2]. That contains the height integral, which carries mass
        # error and not real acceleration: 20 percent extra mass would make every tilt 20 percent too small.
        forward, left = c * accel[0] + si * accel[1], -si * accel[0] + c * accel[1]
        pitch = np.arctan2(forward, GRAVITY)
        roll = np.arctan2(-left * np.cos(pitch), GRAVITY)
        self.angle_ref = np.array([
            np.clip(roll, -g.tilt_max, g.tilt_max), np.clip(pitch, -g.tilt_max, g.tilt_max), ref.yaw])

    def _rate(self, s: State, angles: np.ndarray, dt: float) -> np.ndarray:
        g = self.g
        if self.last_omega is not None:
            alpha = 1 - np.exp(-g.d_cutoff * dt)
            self.omega_dot += alpha * ((s.omega - self.last_omega) / dt - self.omega_dot)
        self.last_omega = s.omega.copy()

        error = self.rate_ref - s.omega
        accel = g.kp * error + self.rate_integral - g.kd * self.omega_dot
        # Thrust points along body z, so divide by the vertical part of that axis.
        vertical = max(np.cos(angles[0]) * np.cos(angles[1]), 0.5)
        thrust = self.p.mass * max(GRAVITY + self.accel_ref[2], 0.0) / vertical

        motors, achieved = self.mixer.mix(thrust, self.inertia * accel)
        self.wrench = np.array([thrust, *(self.inertia * accel)])
        missing = self.wrench - achieved
        self.lacking = np.where(np.abs(missing) > 1e-9, np.sign(missing), 0)
        hold = self.lacking[1:] * error > 0
        self.rate_integral += np.where(hold, 0.0, g.rate_integral * g.kp * error * dt)
        return motors
