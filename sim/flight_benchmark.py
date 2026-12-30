"""One rough flight for every controller, on true state or on an estimator. Prints a table.

Run from the repo root:  python -m sim.flight_benchmark
Take off from the floor to 1 m, get pushed at 6 s, step 1 m sideways at 10 s.
Delay and uneven motors are always on. "true state" adds white noise to the truth. "EKF" flies on simulated sensors.

SI units and radians. World frame: x forward, y left, z up.

On the EKF, height is judged by the truth. Sideways is judged by the estimate, because nothing on the drone
measures x or y: the best a controller can do is hold the estimate. How far the estimate itself wanders is `drift`.
"""
from concurrent.futures import ProcessPoolExecutor
from itertools import product

import numpy as np

from control.ekf import EKF
from control.lqr import LQR
from control.params import OWN_SENSORS
from control.pid import RATE_HZ, CascadedPID, Reference
from sim.path_benchmark import WORKERS
from sim.run import CASES, Imperfections, Push, simulate, step_metrics

CONTROLLERS = {"PID": CascadedPID, "LQR": LQR}
SOURCES = {"true state": None, "EKF": EKF}
SEEDS = range(3)
BAND = 0.02  # m, settling band
PUSH = Push(6.0, 0.1, (0.35, 0, 0))  # 0.035 N s, which changes the speed by 0.5 m/s
# Fixed before the PID was tuned. The LQR and the EKF get them unchanged.
STEP_LIMITS = {"overshoot": 0.10, "settling": 4.0, "rms": 0.01}  # fraction, s, m
LIMITS = {**{f"{move} {k}": v for move in ("takeoff", "side step") for k, v in STEP_LIMITS.items()},
          "push largest error": 0.35, "push recovery": 3.0}  # m, s to stay within 5 cm
# Only on an estimator. Fixed on 2026-12-29, before the first flight on the EKF.
EKF_LIMITS = {"hover rms": 0.05, "speed error": 0.10}  # m sideways from the estimate, m/s RMS on the worst axis


def side_step_at_10_s(t):
    return Reference(np.array([0, 1.0 if t >= 10 else 0.0, 1.0]))


def fly(name, case, seed, estimator=None, sensors=OWN_SENSORS):
    return simulate(CONTROLLERS[name](), side_step_at_10_s, 16, CASES[case], (PUSH,),
                    Imperfections(), seed, estimator=estimator, sensors=sensors)


def rough_flight(run) -> dict[str, float]:
    *flight, source = run
    log = fly(*flight, estimator=SOURCES[source] and SOURCES[source]())
    return measure(log) | {"most thrust used": float(log["motors"].max() / CASES[flight[1]].thrust_max)}


def measure(log) -> dict[str, float]:
    t, pos = log["t"], log["pos"].copy()
    if "est_pos" in log:
        pos[:, :2] = log["est_pos"][:, :2]
    up, after, side = t < 6, (t >= 6) & (t < 10), t >= 10
    distance = np.linalg.norm(pos[after] - [0, 0, 1], axis=1)
    outside = np.flatnonzero(distance > 0.05)
    values = (*step_metrics(t[up], pos[up, 2], pos[0, 2], 1.0, BAND),
              *step_metrics(t[side], pos[side, 1], 0.0, 1.0, BAND),
              distance.max(), outside[-1] / RATE_HZ if len(outside) else 0.0)
    result = dict(zip(LIMITS, map(float, values), strict=True))
    if "est_pos" in log:
        hover = (t >= 4) & (t < 6)
        result["hover rms"] = float(np.sqrt(np.mean(np.sum(pos[hover, :2] ** 2, axis=1))))
        result["speed error"] = float(np.sqrt(np.mean((log["est_vel"] - log["vel"]) ** 2, axis=0)).max())
        result["drift"] = float(np.hypot(*(log["est_pos"] - log["pos"])[-1, :2]))
    return result


def rough_flights(sources=tuple(SOURCES)) -> dict[tuple, dict[str, float]]:
    """Independent flights, so they run in parallel."""
    runs = list(product(CONTROLLERS, CASES, SEEDS, sources))
    with ProcessPoolExecutor(WORKERS) as pool:
        return dict(zip(runs, pool.map(rough_flight, runs)))


def table(results) -> str:
    columns = list(product(CONTROLLERS, dict.fromkeys(run[3] for run in results)))
    rows = ["| Worst of all drones and seeds | " + " | ".join(f"{n}, {s}" for n, s in columns) + " | Limit |",
            "|---|" + "---|" * (len(columns) + 1)]
    for key, limit in (LIMITS | EKF_LIMITS | {"drift": None, "most thrust used": None}).items():
        cells = []
        for name, source in columns:
            runs = [r for r in results if (r[0], r[3]) == (name, source) and key in results[r]]
            run = max(runs, key=lambda r: results[r][key], default=None)
            cells.append(f"{results[run][key]:.4f} ({run[1]}, seed {run[2]})" if run else "")
        rows.append(f"| {key} | " + " | ".join(cells) + f" | {limit or 'none'} |")
    return "\n".join(rows)


if __name__ == "__main__":
    print(table(rough_flights()))
