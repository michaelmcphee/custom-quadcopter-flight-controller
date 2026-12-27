"""Cascaded PID: signs and linear margins. Limits were fixed before tuning. Flights are in test_flight.py."""
import numpy as np

from control.params import CRAZYFLIE as P
from control.params import GRAVITY
from control.pid import CascadedPID, Gains, Reference, State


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


# 4. Tilt

def test_height_integral_does_not_change_the_tilt():
    """The height integral carries mass error. It is not real vertical acceleration, so tilt must ignore it."""
    ref = Reference(np.zeros(3), accel=np.array([1.0, 0, 0]))
    still = State(np.zeros(3), np.zeros(3), np.array([1.0, 0, 0, 0]), np.zeros(3))
    for integral in (0.0, 0.2 * GRAVITY, -0.2 * GRAVITY):  # what a mass error of 20 percent leaves behind
        c = CascadedPID()
        c.vel_integral[2] = integral
        c.update(still, ref)
        assert np.isclose(c.angle_ref[1], np.arctan2(1.0, GRAVITY))
