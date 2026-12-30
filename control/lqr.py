"""LQR with integral action for position and yaw. No simulator code here, so it can be ported to C.

SI units and radians. World frame: x forward, y left, z up. Body rates are in the body frame.
Quaternions are [w, x, y, z], body to world.

Plant, per axis, near hover. The axes do not interact in this model, so each gets its own LQR.
    x and y:  [q, position, velocity, angle, rate, angular acceleration]
    z:        [q, height, velocity, acceleration]
    yaw:      [q, angle, rate, angular acceleration]
    q' = position error (the integral), and the last state follows the motors: a' = (command - a) / tau

An LQR picks the gain K in u = -K x that minimises the sum of (x/x_max)^2 + (u/u_max)^2. All gains of
an axis come from one calculation, so the interaction between fast and slow loops is already in it.

What differs from the textbook
    Motor state: nobody measures it. We run the lag model on our own commands instead. With an exact
        model this changes no pole, but the 60 degree margin guarantee of LQR no longer applies.
        The margins have to be checked, see tests/test_lqr.py.
    Limits: K x is regrouped into speed, then tilt, then torque, as in a cascade. This is the same
        linear law, but it gives a place to limit speed and tilt.
    Target steps: the integral also counts velocity error, see `split_integral`.

Everything runs at 500 Hz. SciPy is only used to compute gains. The C version needs only the numbers.
"""
from dataclasses import dataclass

import numpy as np
from scipy.linalg import expm, solve_discrete_are

from control.mixer import Mixer
from control.params import GRAVITY, OWN_DRONE, QuadParams
from control.pid import DT, Reference, State, euler


def axis_model(tau: float, tilts: bool, dt: float = DT) -> tuple[np.ndarray, np.ndarray]:
    """Exact discrete model for a command that is constant during each step."""
    n = 6 if tilts else 4
    a = np.diag(np.ones(n - 1), 1)  # each state is the derivative of the one before it
    if tilts:
        a[2, 3] = GRAVITY  # velocity' = g * angle
    a[-1, -1] = -1 / tau
    b = np.zeros((n, 1))
    b[-1] = 1 / tau
    block = expm(np.block([[a, b], [np.zeros((1, n + 1))]]) * dt)
    return block[:n, :n], block[:n, n:]


def lqr(a: np.ndarray, b: np.ndarray, x_max, u_max: float) -> np.ndarray:
    """Bryson's rule: a state at x_max costs as much as a command at u_max. Use inf for "do not care"."""
    q, r = np.diag(1 / np.array(x_max, float) ** 2), np.array([[1 / u_max**2]])
    p = solve_discrete_are(a, b, q, r)
    return np.linalg.solve(r + b.T @ p @ b, b.T @ p @ a)[0]


def split_integral(a: np.ndarray, b: np.ndarray, k: np.ndarray, dt: float = DT) -> tuple[float, float]:
    """Keep a target step from charging the integral. Feedback, poles and margins stay the same.

    Part of the position gain moves into the integral: its input becomes error + c * velocity error.
    The rest, k_step, is what a jump in the target sees. We choose it so that the zero this creates
    cancels the slowest closed-loop pole, which would otherwise show up as overshoot and a long tail.
    A disturbance still sees the full gain. Returns (k_step, c).
    """
    poles = np.linalg.eigvals(a - b @ k[None])
    slow = poles[np.argmax(np.abs(poles))]
    if abs(slow.imag) > 1e-9:
        raise ValueError("the slowest pole is not real, so a real zero cannot cancel it")
    k_step = k[0] * dt / (1 - slow.real)
    return k_step, (k[1] - k_step) / k[0]


@dataclass(frozen=True)
class Weights:
    """Largest acceptable value of each state and command. These are design choices.

    The body rate limit sets the robustness. At 5 rad/s the tilt loop had only 35 degrees of phase
    margin, because the predicted motor state cannot see what the motors really did.
    """
    # integral m s, position m, velocity m/s, tilt rad, rate rad/s, angular acceleration rad/s^2
    xy: tuple[float, ...] = (0.2, 0.15, 0.5, 0.35, 1.0, np.inf)
    xy_command: float = 200.0  # rad/s^2
    # The height integral learns a wrong mass, with a pole at 1.5 rad/s. At 0.2 it was 0.5 rad/s, too slow for a
    # drone whose mass is an estimate. The faster integral costs 2 degrees of phase margin.
    z: tuple[float, ...] = (0.07, 0.1, 0.5, np.inf)
    z_command: float = 5.0  # m/s^2
    yaw: tuple[float, ...] = (0.2, 0.2, 0.75, np.inf)
    yaw_command: float = 10.0  # rad/s^2
    tilt_max: float = np.radians(20)  # same limits as the PID, for a fair comparison
    speed_max: float = 1.0  # m/s


class LQR:
    def __init__(self, params: QuadParams = OWN_DRONE, weights: Weights | None = None):
        self.p = params
        self.w = w = weights or Weights()
        self.mixer = Mixer(params)
        self.inertia = np.array(params.inertia)
        self.decay = np.exp(-DT / params.motor_tau)

        tilt_model, short_model = axis_model(params.motor_tau, True), axis_model(params.motor_tau, False)
        self.k_xy = lqr(*tilt_model, w.xy, w.xy_command)
        self.k_z = lqr(*short_model, w.z, w.z_command)
        self.k_yaw = lqr(*short_model, w.yaw, w.yaw_command)

        # Regroup into: speed = kx * error, acceleration = kv * speed error + ki * integral.
        steps, self.c = np.array([split_integral(*m, k) for m, k in (
            (tilt_model, self.k_xy), (tilt_model, self.k_xy), (short_model, self.k_z))]).T
        self.yaw_step, self.yaw_c = split_integral(*short_model, self.k_yaw)
        per_angle = GRAVITY / self.k_xy[3]  # angular acceleration command to horizontal acceleration
        gains = np.array([per_angle * self.k_xy[:3], per_angle * self.k_xy[:3], self.k_z[:3]])
        self.ki, self.kv = gains[:, 0], gains[:, 2]
        self.kx = steps * [per_angle, per_angle, 1] / self.kv
        self.reset()

    def reset(self):
        self.integral = np.zeros(3)  # m s, world frame
        self.yaw_integral = 0.0  # rad s
        # Predicted thrust and torques. Starts at hover: a wrong start is forgotten in about 0.2 s.
        self.wrench = np.array([self.p.mass * GRAVITY, 0, 0, 0])

    def update(self, s: State, ref: Reference) -> np.ndarray:
        """Call at RATE_HZ. Returns the four commanded motor thrusts, N."""
        w = self.w
        angles = euler(s.quat)
        # Thrust points along body z, so only this part of it lifts.
        vertical = max(np.cos(angles[0]) * np.cos(angles[1]), 0.5)
        lift = self.wrench[0] * vertical / self.p.mass - GRAVITY
        spin = self.wrench[1:] / self.inertia

        # Position and velocity to acceleration
        speed_ref = np.clip(ref.vel + self.kx * (ref.pos - s.pos), -w.speed_max, w.speed_max)
        accel = ref.accel + self.kv * (speed_ref - s.vel) + self.ki * self.integral
        charge = (speed_ref - ref.vel) / self.kx + self.c * (ref.vel - s.vel)
        horizontal_max = GRAVITY * np.tan(w.tilt_max)
        size = np.hypot(*accel[:2])
        tilt_limited = size > horizontal_max
        if tilt_limited:
            accel[:2] *= horizontal_max / size

        # Horizontal acceleration to tilt, in the direction the drone faces
        cos, sin = np.cos(angles[2]), np.sin(angles[2])
        forward, left = cos * accel[0] + sin * accel[1], -sin * accel[0] + cos * accel[1]
        tilt_ref = np.arctan2([-left, forward], GRAVITY)

        # Tilt, yaw and height to commands. Each one ends with the predicted motor state.
        k = self.k_xy
        tilt_command = k[3] * (tilt_ref - angles[:2]) - k[4] * s.omega[:2] - k[5] * spin[:2]
        yaw_error = (ref.yaw - angles[2] + np.pi) % (2 * np.pi) - np.pi
        yaw_command = (self.yaw_step * yaw_error + self.k_yaw[0] * self.yaw_integral
                       - self.k_yaw[2] * s.omega[2] - self.k_yaw[3] * spin[2])
        lift_command = accel[2] - self.k_z[3] * (lift - ref.accel[2])

        thrust = self.p.mass * max(GRAVITY + lift_command, 0.0) / vertical
        wanted = np.array([thrust, *(self.inertia * [*tilt_command, yaw_command])])
        motors, achieved = self.mixer.mix(thrust, wanted[1:])
        self.wrench = self.decay * self.wrench + (1 - self.decay) * achieved

        # Anti-windup: hold an integral while a limit blocks what it asks for.
        missing = wanted - achieved
        missing[np.abs(missing) < 1e-9] = 0
        yaw_charge = yaw_error - self.yaw_c * s.omega[2]
        hold = np.array([tilt_limited, tilt_limited, missing[0] * charge[2] > 0])
        self.integral += np.where(hold, 0.0, charge * DT)
        if missing[3] * yaw_charge <= 0:
            self.yaw_integral += yaw_charge * DT
        return motors
