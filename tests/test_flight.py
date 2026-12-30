"""Simulated steps and pushes. Every controller flies the same tests against the same limits.

The limits are in sim/flight_benchmark.py. They were fixed before the PID was tuned. The LQR gets them unchanged.
Nominal means true state, no delay, exact parameters.
"""
from dataclasses import replace

import numpy as np
import pytest

from control.lqr import LQR
from control.params import CRAZYFLIE, GRAVITY, OWN_DRONE
from control.pid import CascadedPID, Gains, Reference, euler
from sim.flight_benchmark import (BAND, CONTROLLERS, LIMITS, PUSH, SEEDS, STEP_LIMITS, measure, rough_flights,
                                  side_step_at_10_s)
from sim.run import CASES, Imperfections, Push, simulate, step_metrics


def hold(*pos, yaw=0.0):
    return lambda t: Reference(np.array(pos, float), yaw)


def within(metrics, limits=tuple(STEP_LIMITS.values())):
    return all(m < limit for m, limit in zip(metrics, limits, strict=True))


@pytest.fixture(scope="module")
def flights():
    return rough_flights(["true state"])


@pytest.mark.parametrize("name", CONTROLLERS)
@pytest.mark.parametrize("axis", [0, 1, 2])
def test_nominal_step(name, axis):
    start = np.array([0, 0, 1.0])
    target = start + np.eye(3)[axis]
    log = simulate(CONTROLLERS[name](), hold(*target), 6, start=start)
    metrics = step_metrics(log["t"], log["pos"][:, axis], start[axis], target[axis], BAND)
    assert within(metrics), metrics


@pytest.mark.parametrize("name", CONTROLLERS)
def test_nominal_yaw_step(name):
    log = simulate(CONTROLLERS[name](), hold(0, 0, 1, yaw=1.0), 6, start=(0, 0, 1))
    yaw = np.array([euler(q)[2] for q in log["quat"]])
    metrics = step_metrics(log["t"], yaw, 0.0, 1.0, 0.02)
    assert within(metrics), metrics
    assert np.abs(log["pos"] - [0, 0, 1]).max() < 0.05


@pytest.mark.parametrize("name", CONTROLLERS)
@pytest.mark.parametrize("case", CASES)
def test_takeoff_push_and_side_step_with_imperfections(name, case, flights):
    """Worst of all seeds."""
    for seed in SEEDS:
        result = flights[name, case, seed, "true state"]
        failed = {k: result[k] for k, limit in LIMITS.items() if not result[k] < limit}
        assert not failed, f"seed {seed}"


@pytest.mark.parametrize("name", CONTROLLERS)
def test_flies_with_little_thrust(name):
    """72 g and 1.25 times the hover thrust: an overweight build on a tired, nearly empty battery."""
    weak = replace(OWN_DRONE, mass=0.072, thrust_max=1.25 * 0.072 * GRAVITY / 4)
    result = measure(simulate(CONTROLLERS[name](), side_step_at_10_s, 16, weak, (PUSH,), Imperfections()))
    assert not {k: result[k] for k, limit in LIMITS.items() if not result[k] < limit}


@pytest.mark.parametrize("name", CONTROLLERS)
def test_integral_removes_a_steady_side_force(name):
    log = simulate(CONTROLLERS[name](), hold(0, 0, 1), 10, pushes=(Push(0, 10, (0.05, 0, 0)),), start=(0, 0, 1))
    assert np.abs(log["pos"][-500:] - [0, 0, 1]).max() < 0.01


@pytest.mark.parametrize("controller", [CascadedPID(CRAZYFLIE, Gains(CRAZYFLIE)), LQR(CRAZYFLIE)], ids=["PID", "LQR"])
def test_design_works_for_another_drone(controller):
    """The gains come from the parameters. Our own are estimates, so check with a drone whose numbers are published."""
    push = Push(6.0, 0.1, (0.15, 0, 0))  # same change of speed as PUSH, on 29 g
    log = simulate(controller, side_step_at_10_s, 16, CRAZYFLIE, (push,), Imperfections())
    result = measure(log)
    assert not {k: result[k] for k, limit in LIMITS.items() if not result[k] < limit}
