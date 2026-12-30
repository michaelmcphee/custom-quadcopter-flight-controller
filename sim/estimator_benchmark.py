"""The EKF listens to recorded flights. Prints its errors, saves a plot.

Run from the repo root:  python -m sim.estimator_benchmark
The drone flies the windy figure eight on its true state plus noise. The EKF only listens, so its errors
cannot disturb the flight. The baseline is the same filter with no range and no flow, which is the IMU alone.

SI units and radians. World frame: x forward, y left, z up.
"""
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass, replace
from itertools import product

import numpy as np

from control.ekf import ANGLE, EKF, N
from control.params import OWN_SENSORS
from control.pid import State
from sim.path_benchmark import DURATION, OUT, SEEDS, WORKERS
from sim.sensor_demo import flow_speed, record
from sim.sensors import Sensors, rough_start

HONESTY_SEEDS = range(20)
# Worst of SEEDS, RMS over the whole flight, per axis. Fixed on 2026-12-29, before the first run.
LIMITS = {"height": 0.02, "speed": 0.10, "tilt": np.radians(3.5)}  # m, m/s, rad
HONESTY_LIMITS = (0.7, 1.5)


@dataclass
class Listening:
    error: np.ndarray  # truth minus estimate, one row of 15 per step, same order as the EKF error state
    std: np.ndarray  # what the filter thinks the size of that error is
    honesty: np.ndarray  # per step: squared error over predicted variance, per state. 1 is honest, above 1 is overconfident.
    rejected: int

    def rms(self) -> dict[str, float]:
        size = np.sqrt(np.mean(self.error**2, axis=0))
        return {"height": size[2], "speed": size[3:6].max(), "tilt": size[6:8].max()}

    def drift(self) -> tuple[float, float]:
        """Sideways distance, m, and yaw, rad, at the end of the flight."""
        return float(np.hypot(*self.error[-1, :2])), float(abs(self.error[-1, 8]))


def turn_between(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Rotation vector that turns quaternion a into b, in the body frame of a. For small angles."""
    w, v = a @ b, a[0] * b[1:] - b[0] * a[1:] - np.cross(a[1:], b[1:])
    return 2 * np.sign(w) * v


def listen(log, measurements, sensors: Sensors, params=OWN_SENSORS, seed=0) -> Listening:
    """`sensors` is only used for its true biases."""
    ekf = EKF(params)
    ekf.start(rough_start(State(*(log[k][0] for k in ("pos", "vel", "quat", "omega"))), seed))
    error, std, honesty = np.empty((len(measurements), N)), np.empty((len(measurements), N)), np.empty(len(measurements))
    for k, m in enumerate(measurements):
        s = ekf.update(m)
        error[k] = np.concatenate([log["pos"][k] - s.pos, log["vel"][k] - s.vel, turn_between(s.quat, log["quat"][k]),
                                   sensors.gyro_bias - ekf.gyro_bias, sensors.accel_bias - ekf.accel_bias])
        std[k] = np.sqrt(np.diag(ekf.cov))
        honesty[k] = error[k] @ np.linalg.solve(ekf.cov, error[k]) / N
    return Listening(error, std, honesty, ekf.rejected)


def run(job):
    name, seed = job
    log, m = record(seed=seed)
    if name == "IMU alone":
        m = [replace(x, range=None, flow=None) for x in m]
    result = listen(log, m, Sensors(OWN_SENSORS, seed), seed=seed)
    return result, log["vel"][:, 0], [(k, flow_speed(m, k)) for k, x in enumerate(m) if x.flow is not None]


def run_all(jobs=tuple(product(("EKF",), HONESTY_SEEDS))) -> dict:
    with ProcessPoolExecutor(WORKERS) as pool:
        return dict(zip(jobs, pool.map(run, jobs)))


def table(results) -> str:
    rows = [f"| RMS error, worst of {len(SEEDS)} seeds | IMU alone | EKF | Limit |", "|---|---|---|---|"]
    for key, scale, unit in (("height", 100, "cm"), ("speed", 1, "m/s"), ("tilt", 180 / np.pi, "degrees")):
        worst = [scale * max(results[n, s][0].rms()[key] for s in SEEDS) for n in ("IMU alone", "EKF")]
        rows.append(f"| {key}, {unit} | {worst[0]:.2f} | {worst[1]:.2f} | {scale * LIMITS[key]:.2f} |")
    for i, (label, scale) in enumerate((("sideways drift at the end, m", 1), ("yaw drift at the end, degrees", 180 / np.pi))):
        worst = [scale * max(results[n, s][0].drift()[i] for s in SEEDS) for n in ("IMU alone", "EKF")]
        rows.append(f"| {label} | {worst[0]:.2f} | {worst[1]:.2f} | none |")
    return "\n".join(rows)


def plot(results, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    ink, muted, faint, purple = "#191919", "#666666", "#c4c4c4", "#7a4fd0"
    plt.rcParams.update({"font.size": 10, "text.color": ink, "axes.labelcolor": muted, "xtick.color": muted,
                         "ytick.color": muted, "axes.edgecolor": "#cccccc"})
    fig, (speed, height, side) = plt.subplots(3, 1, figsize=(8, 9.5), sharex=True, height_ratios=(1.5, 1, 1),
                                              layout="constrained")
    fig.suptitle("EKF listening to simulated flights in gusty wind", x=0.01, ha="left", fontsize=12)
    ekf, true_speed, flow = results["EKF", 0]
    t = np.arange(len(true_speed)) * DURATION / len(true_speed)
    k, dots = np.array(flow).T
    speed.plot(t[k.astype(int)], dots, ".", ms=2.5, color=faint, label="single flow readings")
    speed.plot(t, true_speed, color=ink, lw=2, label="true")
    speed.plot(t, true_speed - ekf.error[:, 3], color=purple, lw=1.5, label="EKF")
    speed.set_title("Forward speed (m/s), seed 0", loc="left", fontsize=10)
    speed.legend(frameon=False, loc="upper right", bbox_to_anchor=(1, 1.13), ncols=3, markerscale=4)
    for ax, i, scale, title in ((height, 2, 100, "Height error (cm)"), (side, 0, 100, "Forward position error (cm)")):
        ax.fill_between(t, -2 * scale * ekf.std[:, i], 2 * scale * ekf.std[:, i], color=purple, alpha=0.15, lw=0,
                        label="what the EKF expects, 2 standard deviations")
        for n, s in enumerate(SEEDS):
            ax.plot(t, scale * results["EKF", s][0].error[:, i], color=purple, lw=1, label=None if n else "EKF, five seeds")
        ax.set_title(title, loc="left", fontsize=10)
    height.legend(frameon=False, loc="upper right", bbox_to_anchor=(1, 1.21), ncols=2)
    side.set_xlabel("time (s)")
    side.set_xlim(0, DURATION)
    for ax in (speed, height, side):
        ax.grid(color="#eeeeee", lw=0.8)
        ax.set_axisbelow(True)
        ax.spines[["top", "right"]].set_visible(False)
    fig.savefig(path, dpi=150, facecolor="white")
    plt.close(fig)


def main():
    OUT.mkdir(exist_ok=True)
    results = run_all([*product(("EKF",), HONESTY_SEEDS), *product(("IMU alone",), SEEDS)])
    print(table(results))
    flights = [results["EKF", s][0] for s in HONESTY_SEEDS]
    print(f"\nHonesty over {len(flights)} seeds: {np.mean([f.honesty.mean() for f in flights]):.2f} "
          f"(1 is honest, limits {HONESTY_LIMITS[0]} to {HONESTY_LIMITS[1]})")
    ratio = np.mean([np.mean((f.error / f.std) ** 2, axis=0) for f in flights], axis=0).reshape(5, 3)
    for name, row in zip(("position", "velocity", "angle", "gyro bias", "accelerometer bias"), ratio):
        print(f"  {name}: " + ", ".join(f"{axis} {x:.2f}" for axis, x in zip("xyz", row)))
    end = np.array([f.error[-1] for f in flights])
    print(f"At the end: forward {100 * end[:, 0].std():.0f} cm, left {100 * end[:, 1].std():.0f} cm, "
          f"yaw {np.degrees(end[:, ANGLE][:, 2].std()):.1f} degrees standard deviation. "
          f"The EKF expected {100 * flights[0].std[-1, 0]:.0f} cm, {100 * flights[0].std[-1, 1]:.0f} cm, "
          f"{np.degrees(flights[0].std[-1, 8]):.1f} degrees.")
    print(f"Readings rejected: {sum(f.rejected for f in flights)}")
    plot(results, OUT / "estimator.png")


if __name__ == "__main__":
    main()
