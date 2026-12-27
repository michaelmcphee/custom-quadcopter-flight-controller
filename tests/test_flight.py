"""Simulated steps and pushes. Every controller flies the same tests against the same limits.

The limits were fixed before the PID was tuned. The LQR gets them unchanged.
Nominal means true state, no delay, exact parameters. Run this file with `python -m` to print the numbers.
"""
from concurrent.futures import ProcessPoolExecutor
from itertools import product

import numpy as np
import pytest

from control.lqr import LQR
from control.pid import RATE_HZ, CascadedPID, Reference, euler
from sim.run import CASES, Imperfections, Push, simulate, step_metrics

CONTROLLERS = {"PID": CascadedPID, "LQR": LQR}
SEEDS = range(3)
BAND = 0.02  # m, settling band
STEP_LIMITS = {"overshoot": 0.10, "settling": 4.0, "rms": 0.01}  # fraction, s, m
LIMITS = {**{f"{move} {k}": v for move in ("takeoff", "side step") for k, v in STEP_LIMITS.items()},
          "push largest error": 0.35, "push recovery": 3.0}  # m, s to stay within 5 cm


def hold(*pos, yaw=0.0):
    return lambda t: Reference(np.array(pos, float), yaw)


def within(metrics, limits=tuple(STEP_LIMITS.values())):
    return all(m < limit for m, limit in zip(metrics, limits, strict=True))


def side_step_at_10_s(t):
    return Reference(np.array([0, 1.0 if t >= 10 else 0.0, 1.0]))


def rough_flight(run) -> dict[str, float]:
    """Take off, get pushed at 6 s, step 1 m sideways at 10 s. Noise, delay and uneven motors are on."""
    name, case, seed = run
    log = simulate(CONTROLLERS[name](), side_step_at_10_s, 16, CASES[case], (Push(6.0, 0.1, (0.15, 0, 0)),),
                   Imperfections(), seed)
    t, pos = log["t"], log["pos"]
    up, after, side = t < 6, (t >= 6) & (t < 10), t >= 10
    distance = np.linalg.norm(pos[after] - [0, 0, 1], axis=1)
    outside = np.flatnonzero(distance > 0.05)
    values = (*step_metrics(t[up], pos[up, 2], pos[0, 2], 1.0, BAND),
              *step_metrics(t[side], pos[side, 1], 0.0, 1.0, BAND),
              distance.max(), outside[-1] / RATE_HZ if len(outside) else 0.0)
    return dict(zip(LIMITS, map(float, values), strict=True))


def rough_flights():
    runs = list(product(CONTROLLERS, CASES, SEEDS))
    with ProcessPoolExecutor(6) as pool:
        return dict(zip(runs, pool.map(rough_flight, runs)))


@pytest.fixture(scope="module")
def flights():
    return rough_flights()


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
        result = flights[name, case, seed]
        failed = {k: v for k, v in result.items() if not v < LIMITS[k]}
        assert not failed, f"seed {seed}"


@pytest.mark.parametrize("name", CONTROLLERS)
def test_integral_removes_a_steady_side_force(name):
    log = simulate(CONTROLLERS[name](), hold(0, 0, 1), 10, pushes=(Push(0, 10, (0.02, 0, 0)),), start=(0, 0, 1))
    assert np.abs(log["pos"][-500:] - [0, 0, 1]).max() < 0.01


if __name__ == "__main__":
    results = rough_flights()
    print("| Worst of all drones and seeds | " + " | ".join(CONTROLLERS) + " | Limit |")
    print("|---|" + "---|" * (len(CONTROLLERS) + 1))
    for key, limit in LIMITS.items():
        worst = []
        for name in CONTROLLERS:
            run = max((r for r in results if r[0] == name), key=lambda r: results[r][key])
            worst.append(f"{results[run][key]:.4f} ({run[1]}, seed {run[2]})")
        print(f"| {key} | " + " | ".join(worst) + f" | {limit} |")
