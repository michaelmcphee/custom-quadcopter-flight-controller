"""Cascaded PID: signs, linear margins, then simulated steps and pushes against numeric limits.

Limits were fixed before tuning. Nominal means true state, no delay, exact parameters.
"""
from dataclasses import replace

import numpy as np
import pytest

from control.params import CRAZYFLIE as P
from control.params import GRAVITY
from control.pid import CascadedPID, Gains, Reference, State, euler
from sim.run import Imperfections, Push, simulate, step_metrics

BAND = 0.02  # m, settling band
ROUGH = Imperfections()
CASES = {
    "noise, delay, uneven motors": P,
    "mass +20%": replace(P, mass=1.2 * P.mass),
    "mass -20%": replace(P, mass=0.8 * P.mass),
    "motor lag +20%": replace(P, motor_tau=1.2 * P.motor_tau),
    "inertia +45%": replace(P, inertia=tuple(1.45 * np.array(P.inertia))),  # Menagerie's value
}


def hold(*pos, yaw=0.0):
    return lambda t: Reference(np.array(pos, float), yaw)


# 1. Signs

def first_wrench(pos=(0, 0, 0), quat=(1, 0, 0, 0), omega=(0, 0, 0), yaw=0.0):
    c = CascadedPID()
    s = State(np.array(pos, float), np.zeros(3), np.array(quat, float), np.array(omega, float))
    return c.mixer.matrix @ c.update(s, Reference(np.zeros(3), yaw))


def test_signs():
    assert first_wrench(pos=(-0.1, 0, 0))[2] > 0  # target ahead: pitch nose down
    assert first_wrench(pos=(0, -0.1, 0))[1] < 0  # target to the left: roll left
    assert first_wrench(pos=(0, 0, -0.1))[0] > P.mass * GRAVITY  # target above: more thrust
    assert first_wrench(yaw=0.1)[3] > 0
    for axis in range(3):
        quat, omega = np.array([1.0, 0, 0, 0]), np.zeros(3)
        quat[1 + axis], omega[axis] = 0.02, 0.1
        assert first_wrench(quat=quat)[1 + axis] < 0
        assert first_wrench(omega=omega)[1 + axis] < 0


# 2. Linear check, written from the block diagram and not from the controller code

def tilt_loop(s, g=None):
    """Loop gain at the torque command: rate, attitude and position feedback through the motor lag."""
    g = g or Gains()
    pole = g.disturbance_pole[0]
    rate = 1 / ((P.motor_tau * s + 1) * s)
    angle = rate / s
    vel = GRAVITY * angle / s
    pos = vel / s
    accel = -(g.kv[0] * (g.kx[0] * pos + vel) * (1 + pole / s) + pole * vel)
    rate_ref = g.ka[0] * (accel / GRAVITY - angle)
    pid = g.kp[0] * (1 + g.rate_integral / s) * (rate_ref - rate)
    return -(pid - g.kd[0] * s / (s / g.d_cutoff + 1) * rate)


def test_loop_margins():
    w = np.geomspace(0.05, 2000, 400_000)
    loop = tilt_loop(1j * w)
    phase = np.unwrap(np.angle(loop))
    crossings = np.flatnonzero(np.diff(np.sign(np.abs(loop) - 1)))
    margins = [(np.angle(-loop[i]) % (2 * np.pi), w[i]) for i in crossings]
    phase_margin = min(min(m, 2 * np.pi - m) for m, _ in margins)
    delay_margin = min(m / wc for m, wc in margins)
    assert np.isfinite(phase).all()
    assert np.degrees(phase_margin) > 45
    assert delay_margin > 0.010  # s. The test delay below is 4 ms plus one 2 ms sample.
    assert np.abs(1 / (1 + loop)).max() < 2.0  # distance to instability


def closed_loop_poles(g):
    """Closed-loop poles are the zeros of 1 + L. Clear the denominators, then find polynomial roots."""
    def characteristic(s):
        return (1 + tilt_loop(s, g)) * s**6 * (P.motor_tau * s + 1) * (s / g.d_cutoff + 1)
    radius, n = 30.0, 16  # samples on a circle give the coefficients of this 8th-order polynomial
    circle = radius * np.exp(2j * np.pi * np.arange(n) / n)
    scaled = np.fft.fft(characteristic(circle)) / n
    assert np.abs(scaled[9:]).max() < 1e-9 * np.abs(scaled).max()  # really is 8th order
    return np.roots((scaled.real / radius ** np.arange(n))[8::-1])


def test_closed_loop_poles_are_stable_and_damped():
    poles = closed_loop_poles(Gains())
    assert poles.real.max() < -0.5
    assert (-poles.real / np.abs(poles)).min() > 0.5


# 3. Simulation

@pytest.mark.parametrize("axis", [0, 1, 2])
def test_nominal_step(axis):
    start = np.array([0, 0, 1.0])
    target = start + np.eye(3)[axis]
    log = simulate(CascadedPID(), hold(*target), 6, start=start)
    overshoot, settling, rms = step_metrics(log["t"], log["pos"][:, axis], start[axis], target[axis], BAND)
    assert overshoot < 0.10 and settling < 4.0 and rms < 0.01


def test_nominal_yaw_step():
    log = simulate(CascadedPID(), hold(0, 0, 1, yaw=1.0), 6, start=(0, 0, 1))
    yaw = np.array([euler(q)[2] for q in log["quat"]])
    overshoot, settling, rms = step_metrics(log["t"], yaw, 0.0, 1.0, 0.02)
    assert overshoot < 0.10 and settling < 4.0 and rms < 0.01
    assert np.abs(log["pos"] - [0, 0, 1]).max() < 0.05


@pytest.mark.parametrize("name", CASES)
def test_takeoff_step_and_push_with_imperfections(name):
    """Same limits as nominal, worst of three seeds."""
    push = Push(6.0, 0.1, (0.15, 0, 0))
    def reference(t):
        return Reference(np.array([0, 1.0 if t >= 10 else 0.0, 1.0]))
    for seed in range(3):
        log = simulate(CascadedPID(), reference, 16, CASES[name], (push,), ROUGH, seed)
        t, pos = log["t"], log["pos"]
        up = t < 6
        overshoot, settling, rms = step_metrics(t[up], pos[up, 2], pos[0, 2], 1.0, BAND)
        assert overshoot < 0.10 and settling < 4.0 and rms < 0.01, f"takeoff, seed {seed}"

        after = (t >= 6) & (t < 10)
        distance = np.linalg.norm(pos[after] - [0, 0, 1], axis=1)
        assert distance.max() < 0.35, f"push, seed {seed}"
        assert np.flatnonzero(distance > 0.05)[-1] / 500 < 3.0, f"recovery, seed {seed}"

        side = t >= 10
        overshoot, settling, rms = step_metrics(t[side], pos[side, 1], 0.0, 1.0, BAND)
        assert overshoot < 0.10 and settling < 4.0 and rms < 0.01, f"side step, seed {seed}"


def test_integral_removes_a_steady_side_force():
    log = simulate(CascadedPID(), hold(0, 0, 1), 10, pushes=(Push(0, 10, (0.02, 0, 0)),), start=(0, 0, 1))
    assert np.abs(log["pos"][-500:] - [0, 0, 1]).max() < 0.01
