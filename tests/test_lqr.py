"""LQR: signs, closed-loop poles, margins, and a check that the code does what the design says.

Limits are the ones the PID has to meet, fixed before tuning. No flights here.
"""
import numpy as np
import pytest

from control.lqr import LQR, axis_model, lqr, split_integral
from control.params import CRAZYFLIE as P
from control.params import GRAVITY
from control.pid import DT, Reference, State
from sim.run import CASES

C = LQR()
AXES = {"tilt": (True, C.k_xy), "z": (False, C.k_z), "yaw": (False, C.k_yaw)}


def quat(roll=0.0, pitch=0.0, yaw=0.0):
    """Exact for one angle at a time, first order for several small ones."""
    q = np.array([1, *np.tan(np.array([roll, pitch, yaw]) / 2)])
    return q / np.linalg.norm(q)


# 1. Signs

def first_wrench(pos=(0, 0, 0), vel=(0, 0, 0), q=(1, 0, 0, 0), omega=(0, 0, 0), yaw=0.0):
    c = LQR()
    s = State(*(np.array(v, float) for v in (pos, vel, q, omega)))
    return c.mixer.matrix @ c.update(s, Reference(np.zeros(3), yaw))


def test_signs():
    weight = P.mass * GRAVITY
    assert np.allclose(first_wrench(), [weight, 0, 0, 0], atol=1e-9)  # no error: hover
    assert first_wrench(pos=(-0.1, 0, 0))[2] > 0  # target ahead: pitch nose down
    assert first_wrench(pos=(0, -0.1, 0))[1] < 0  # target to the left: roll left
    assert first_wrench(pos=(0, 0, -0.1))[0] > weight  # target above: more thrust
    assert first_wrench(vel=(0.1, 0, 0))[2] < 0  # each velocity is resisted
    assert first_wrench(vel=(0, 0.1, 0))[1] > 0
    assert first_wrench(vel=(0, 0, 0.1))[0] < weight
    assert first_wrench(yaw=0.1)[3] > 0
    for axis in range(3):
        angle, omega = np.zeros(3), np.zeros(3)
        angle[axis], omega[axis] = 0.04, 0.1
        assert first_wrench(q=quat(*angle))[1 + axis] < 0
        assert first_wrench(omega=omega)[1 + axis] < 0


def test_target_ahead_when_facing_left():
    """Facing +y, a target along +x is on the right: roll right, no pitch."""
    w = first_wrench(pos=(-0.1, 0, 0), q=quat(yaw=np.pi / 2), yaw=np.pi / 2)
    assert w[1] > 0 and abs(w[2]) < 1e-9


# 2. Poles

def design_poles(axis):
    tilts, k = AXES[axis]
    a, b = axis_model(P.motor_tau, tilts)
    return np.linalg.eigvals(a - b @ k[None])


@pytest.mark.parametrize("axis", AXES)
def test_poles_are_stable_and_damped(axis):
    s = np.log(design_poles(axis).astype(complex)) / DT  # back to continuous time, rad/s
    assert s.real.max() < -0.4
    assert (-s.real / np.abs(s)).min() > 0.5


def test_lqr_gain_satisfies_the_optimality_condition():
    """Cost of the gain, from a Lyapunov sum, must rise when any single gain is moved either way."""
    a, b = axis_model(P.motor_tau, False)
    x_max, u_max = (0.2, 0.1, 0.5, np.inf), 5.0
    q, best = np.diag(1 / np.array(x_max) ** 2), lqr(a, b, x_max, u_max)

    def cost(k):
        f = a - b @ k[None]
        w = q + np.outer(k, k) / u_max**2
        for _ in range(16):  # doubling: covers 2^16 steps
            w, f = w + f.T @ w @ f, f @ f
        return np.trace(w)
    for i in range(4):
        for change in (0.97, 1.03):
            k = best.copy()
            k[i] *= change
            assert cost(k) > cost(best)


def mismatched_loop(axis, plant):
    """Closed loop of the real drone, the controller's own motor prediction, and nominal gains.

    State: [plant states, predicted motor state]. The controller thinks in nominal mass and inertia.
    """
    tilts, k = AXES[axis]
    a, b = axis_model(plant.motor_tau, tilts)
    gain = {"tilt": P.inertia[0] / plant.inertia[0], "z": P.mass / plant.mass,
            "yaw": P.inertia[2] / plant.inertia[2]}[axis]
    decay, n = np.exp(-DT / P.motor_tau), len(b)
    command = -np.array([*k[:-1], 0, k[-1]])
    f = np.zeros((n + 1, n + 1))
    f[:n, :n], f[n, n] = a, decay
    return f + np.outer([*(gain * b[:, 0]), 1 - decay], command)


@pytest.mark.parametrize("axis", AXES)
def test_motor_prediction_adds_only_its_own_pole_when_exact(axis):
    expected = np.append(design_poles(axis), np.exp(-DT / P.motor_tau))
    actual = np.linalg.eigvals(mismatched_loop(axis, P))
    assert all(np.abs(actual - p).min() < 1e-6 for p in expected)


@pytest.mark.parametrize("axis", AXES)
@pytest.mark.parametrize("case", CASES)
def test_poles_with_the_wrong_drone(axis, case):
    s = np.log(np.linalg.eigvals(mismatched_loop(axis, CASES[case])).astype(complex)) / DT
    assert s.real.max() < -0.3
    assert (-s.real / np.abs(s)).min() > 0.4


# 3. Margins

def loop_gain(axis, w):
    """Loop broken at the motor command. The motor prediction is part of the controller."""
    tilts, k = AXES[axis]
    a, b = axis_model(P.motor_tau, tilts)
    z = np.exp(1j * w * DT)
    states = np.linalg.solve(z[:, None, None] * np.eye(len(b)) - a, b.astype(complex))[:, :, 0]
    decay = np.exp(-DT / P.motor_tau)
    return states[:, :-1] @ k[:-1] / (1 + k[-1] * (1 - decay) / (z - decay))


def margins(axis):
    w = np.geomspace(0.05, 1500, 40_000)
    loop = loop_gain(axis, w)
    crossings = np.flatnonzero(np.diff(np.sign(np.abs(loop) - 1)))
    angle = np.angle(-loop[crossings]) % (2 * np.pi)
    return (np.degrees(np.minimum(angle, 2 * np.pi - angle).min()), (angle / w[crossings]).min(),
            np.abs(1 / (1 + loop)).max())


@pytest.mark.parametrize("axis", AXES)
def test_loop_margins(axis):
    phase, delay, peak = margins(axis)
    assert phase > 45  # degrees
    assert delay > 0.010  # s. The simulated delay is 4 ms, and the sample time is already in the model.
    assert peak < 2.0


@pytest.mark.parametrize("axis", AXES)
def test_delay_margin_is_the_delay_that_destabilises(axis):
    """Independent check of the margin: add whole samples of delay until a pole leaves the unit circle."""
    tilts, k = AXES[axis]
    a, b = axis_model(P.motor_tau, tilts)
    n, decay = len(b), np.exp(-DT / P.motor_tau)

    def stable(samples):
        size = n + 1 + samples  # plant, prediction, queue of commands on their way to the motors
        command = np.zeros(size)
        command[:n - 1], command[n] = -k[:-1], -k[-1]
        f = np.zeros((size, size))
        f[:n, :n] = a
        f[n] = (1 - decay) * command
        f[n, n] += decay
        f[:n, n + 1] = b[:, 0]  # oldest command
        f[n + 1:-1, n + 2:] = np.eye(samples - 1)
        f[-1] = command
        return np.abs(np.linalg.eigvals(f)).max() < 1

    samples = int(margins(axis)[1] / DT)
    assert stable(samples) and not stable(samples + 1)


# 4. The code against the design

@pytest.mark.parametrize("axis", ["x", "y", "z", "yaw"])
def test_code_matches_the_linear_design(axis):
    """Small target step plus a kick, once with `update` in the loop and once with the matrices."""
    size, kick, steps = 1e-3, 2e-3, 1500
    model, k = AXES["tilt" if axis in "xy" else axis]
    a, b = axis_model(P.motor_tau, model)
    k_step, _ = split_integral(a, b, k)
    ideal, real = np.zeros(len(b)), np.zeros(len(b))
    ideal[2] = real[2] = kick
    c, expected, actual = LQR(), [], []
    side = -1 if axis == "y" else 1  # left acceleration needs negative roll
    for _ in range(steps):
        expected.append(ideal[1:])
        actual.append(real[1:])
        u = -k @ ideal + k_step * size
        ideal = a @ ideal + b[:, 0] * u
        ideal[0] -= DT * size

        pos, vel, angle, omega, target, yaw = np.zeros(3), np.zeros(3), np.zeros(3), np.zeros(3), np.zeros(3), 0.0
        if axis == "yaw":
            angle[2], omega[2], yaw = real[1], real[2], size
        else:
            i = "xyz".index(axis)
            pos[i], vel[i], target[i] = real[1], real[2], size
            if axis != "z":
                angle[1 - i], omega[1 - i] = side * real[3], side * real[4]
        wrench = c.mixer.matrix @ c.update(State(pos, vel, quat(*angle), omega), Reference(target, yaw))
        u = {"x": wrench[2] / P.inertia[1], "y": -wrench[1] / P.inertia[0],
             "z": wrench[0] / P.mass - GRAVITY, "yaw": wrench[3] / P.inertia[2]}[axis]
        real = a @ real + b[:, 0] * u
    # Every state, not just position: position alone does not notice a missing motor-state term.
    expected = np.array(expected)
    assert np.all(np.abs(actual - expected).max(0) < 0.01 * np.abs(expected).max(0))


@pytest.mark.parametrize("axis", AXES)
def test_target_step_has_no_overshoot_from_the_integral(axis):
    """Linear step. The textbook form (all position gain on the target) must overshoot more."""
    model, k = AXES[axis]
    a, b = axis_model(P.motor_tau, model)

    def step(k_target):
        x, y = np.zeros(len(b)), []
        for _ in range(3000):
            y.append(x[1])
            x = a @ x + b[:, 0] * (k_target - k @ x)
            x[0] -= DT
        y = np.array(y)
        return y.max() - 1, np.flatnonzero(np.abs(y - 1) > 0.02)[-1] * DT
    overshoot, settling = step(split_integral(a, b, k)[0])
    assert overshoot < 0.02 and settling < 4.0
    assert step(k[1])[0] > overshoot + 0.05


# 5. Limits

def test_speed_and_tilt_limits_and_no_windup():
    """A target 100 m away: speed command is capped, tilt is capped, and no integral charges at the tilt limit."""
    c = LQR()
    s = State(np.zeros(3), np.array([-5.0, 0, 0]), quat(), np.zeros(3))
    for _ in range(500):
        c.update(s, Reference(np.array([100.0, 0, 0])))
    assert not c.integral[:2].any()
    # At the tilt limit with no rate, the drone wants no more torque.
    c = LQR()
    s = State(np.zeros(3), np.array([-5.0, 0, 0]), quat(pitch=c.w.tilt_max), np.zeros(3))
    assert abs((c.mixer.matrix @ c.update(s, Reference(np.array([100.0, 0, 0]))))[2]) < 1e-9
    # At 1 m/s towards a far target, the speed loop is satisfied: level flight.
    c = LQR()
    s = State(np.zeros(3), np.array([c.w.speed_max, 0, 0]), quat(), np.zeros(3))
    assert abs((c.mixer.matrix @ c.update(s, Reference(np.array([100.0, 0, 0]))))[2]) < 1e-9


def test_height_integral_holds_while_the_motors_are_full():
    c = LQR()
    s = State(np.zeros(3), np.array([0, 0, -5.0]), quat(), np.zeros(3))
    for _ in range(500):
        motors = c.update(s, Reference(np.array([0, 0, 1.0])))
    assert np.allclose(motors, P.thrust_max)
    assert c.integral[2] == 0


def test_feedforward_is_exact_when_there_is_no_error():
    """On the path at the right speed, only the feedforward acceleration is left."""
    c = LQR()
    accel = np.array([0.6, -0.5, 0.3])
    tilt = np.arctan2([-accel[1], accel[0]], [GRAVITY, GRAVITY])
    # Build the exact attitude that reads as these roll and pitch angles.
    qr, qp = quat(roll=tilt[0]), quat(pitch=tilt[1])
    q = np.array([qp[0] * qr[0], qp[0] * qr[1], qp[2] * qr[0], -qp[2] * qr[1]])
    vertical = np.cos(tilt).prod()
    c.wrench[0] = P.mass * (GRAVITY + accel[2]) / vertical
    ref = Reference(np.ones(3), vel=np.array([0.5, -0.4, 0.1]), accel=accel)
    wrench = c.mixer.matrix @ c.update(State(ref.pos, ref.vel, q, np.zeros(3)), ref)
    assert np.allclose(wrench, [c.p.mass * (GRAVITY + accel[2]) / vertical, 0, 0, 0], atol=1e-8)
