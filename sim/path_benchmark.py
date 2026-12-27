"""Every controller flies the same path with the same noise and wind. Prints a table, saves a plot.

Run from the repo root:  python -m sim.path_benchmark
Noise, delay, uneven motors and wind are always on. A seed fixes both the noise and the wind.
To add a controller, add one line to CONTROLLERS.
"""
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass
from itertools import product
from pathlib import Path

import numpy as np

from control.lqr import LQR
from control.path import CENTRE, HOLD, LAP, RAMP, figure_eight, without_feedforward
from control.pid import CascadedPID
from sim.run import CASES, Imperfections, simulate
from sim.wind import Wind

OUT = Path(__file__).parents[1] / "out"
DURATION = HOLD + RAMP + 2 * LAP
SEEDS = range(5)
WORKERS = 6
# name: (controller, reference)
CONTROLLERS = {
    "PID, no feedforward": (CascadedPID, without_feedforward(figure_eight)),
    "PID": (CascadedPID, figure_eight),
    "LQR": (LQR, figure_eight),
}
COLORS = {"PID, no feedforward": "#f47230", "PID": "#257de0", "LQR": "#00b894"}  # colour stays with the controller


@dataclass(frozen=True)
class Tracking:
    """Distance from the reference point, m, from the moment the path starts to move."""
    rms: float
    worst: float


def tracking_error(log) -> Tracking:
    distance = np.linalg.norm(log["pos"] - log["ref"], axis=1)[log["t"] >= HOLD]
    return Tracking(float(np.sqrt(np.mean(distance**2))), float(distance.max()))


def fly(name: str, case: str, seed: int):
    controller, reference = CONTROLLERS[name]
    return simulate(controller(), reference, DURATION, CASES[case], imperfections=Imperfections(), seed=seed,
                    start=CENTRE, wind=Wind())


def score(run) -> Tracking:
    return tracking_error(fly(*run))


def score_all(names=tuple(CONTROLLERS), cases=tuple(CASES), seeds=SEEDS) -> dict[tuple, Tracking]:
    """Independent flights, so they run in parallel. The result does not depend on the order."""
    runs = list(product(names, cases, seeds))
    with ProcessPoolExecutor(WORKERS) as pool:
        return dict(zip(runs, pool.map(score, runs)))


def table(results) -> str:
    rows = ["| Controller | Drone | RMS error, mean of seeds | RMS error, worst seed | Largest error |",
            "|---|---|---|---|---|"]
    for name, case in dict.fromkeys(k[:2] for k in results):
        e = [v for k, v in results.items() if k[:2] == (name, case)]
        rms = [100 * x.rms for x in e]
        rows.append(f"| {name} | {case} | {np.mean(rms):.1f} cm | {max(rms):.1f} cm | "
                    f"{100 * max(x.worst for x in e):.1f} cm |")
    return "\n".join(rows)


def plot(logs, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    ink, muted = "#191919", "#666666"
    plt.rcParams.update({"font.size": 10, "text.color": ink, "axes.labelcolor": muted, "xtick.color": muted,
                         "ytick.color": muted, "axes.edgecolor": "#cccccc"})
    fig, (top, err) = plt.subplots(2, 1, figsize=(8, 9), height_ratios=(1.5, 1), layout="constrained")
    fig.suptitle("Simulated figure eight in gusty wind, nominal drone, seed 0", x=0.01, ha="left", fontsize=12)
    for name, log in logs.items():
        moving = log["t"] >= HOLD
        lap = moving & (log["t"] >= HOLD + RAMP + LAP)  # last lap only, or the lines pile up
        top.plot(*log["pos"][lap, :2].T, color=COLORS[name], lw=2, label=name)
        if name != "PID, no feedforward":  # tens of cm, it would flatten the other two
            distance = 100 * np.linalg.norm(log["pos"] - log["ref"], axis=1)
            err.plot(log["t"][moving] - HOLD, distance[moving], color=COLORS[name], lw=2, label=name)
    top.plot(*log["ref"][lap, :2].T, color=ink, lw=1.2, ls="--", label="target path")
    top.set_aspect("equal")
    top.margins(0.05)
    top.set_title("Last lap from above", loc="left", fontsize=10)
    top.set_xlabel("x, forward (m)")
    top.set_ylabel("y, left (m)")
    top.legend(frameon=False, loc="lower center", bbox_to_anchor=(0.5, 1.05), ncols=len(logs) + 1)
    err.set_title("Distance from the target point (cm), controllers with feedforward", loc="left", fontsize=10)
    err.set_xlabel("time since the path started (s)")
    err.set_ylim(0)
    err.set_xlim(0, DURATION - HOLD)
    err.legend(frameon=False, loc="upper right", bbox_to_anchor=(1, 1.15), ncols=2)
    for ax in (top, err):
        ax.grid(color="#eeeeee", lw=0.8)
        ax.set_axisbelow(True)
        ax.spines[["top", "right"]].set_visible(False)
    fig.savefig(path, dpi=150, facecolor="white")
    plt.close(fig)


def main():
    OUT.mkdir(exist_ok=True)
    print(table(score_all()))
    plot({name: fly(name, "nominal drone", 0) for name in CONTROLLERS}, OUT / "path.png")


if __name__ == "__main__":
    main()
