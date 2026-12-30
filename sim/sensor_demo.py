"""Records the simulated sensors on the windy figure eight, and shows what happens with the IMU alone.

Run from the repo root:  python -m sim.sensor_demo
The drone still flies on its true state plus noise. The sensors only listen. The estimator comes next.

Dead reckoning is the simplest estimator, so it is the baseline for the EKF: turn with the gyro, rotate the
accelerometer into the world frame, remove gravity, integrate twice. Nothing corrects it, so a tilt error a
becomes a false acceleration g * a, and the position error grows with the square of time or faster.
"""
from concurrent.futures import ProcessPoolExecutor

import numpy as np
from scipy.spatial.transform import Rotation

from control.params import GRAVITY, OWN_SENSORS
from control.path import CENTRE, figure_eight
from control.pid import RATE_HZ, CascadedPID
from sim.path_benchmark import DURATION, OUT, SEEDS
from sim.run import Imperfections, simulate
from sim.sensors import Sensors
from sim.wind import Wind


def record(params=OWN_SENSORS, seed=0, seconds=DURATION):
    """Return (true log, one Measurement per controller step)."""
    sensors, measurements = Sensors(params, seed), []
    log = simulate(CascadedPID(), figure_eight, seconds, imperfections=Imperfections(), seed=seed, start=CENTRE,
                   wind=Wind(), on_step=lambda model, data, t: measurements.append(sensors.read(data)))
    return log, measurements


def dead_reckon(log, measurements) -> np.ndarray:
    """Position from the IMU alone, starting from the true state. Trapezoidal rule."""
    gyro, accel = (np.array([getattr(m, k) for m in measurements]) for k in ("gyro", "accel"))
    dt = 1 / RATE_HZ
    rot = np.empty((len(gyro), 3, 3))
    rot[0] = Rotation.from_quat(log["quat"][0], scalar_first=True).as_matrix()
    turns = Rotation.from_rotvec((gyro[1:] + gyro[:-1]) / 2 * dt).as_matrix()
    for k, turn in enumerate(turns):
        rot[k + 1] = rot[k] @ turn
    world = np.einsum("kij,kj->ki", rot, accel) - [0, 0, GRAVITY]

    def integrate(rate, start):
        return start + np.vstack([np.zeros(3), np.cumsum((rate[1:] + rate[:-1]) / 2 * dt, axis=0)])
    return integrate(integrate(world, log["vel"][0]), log["pos"][0])


def fly(seed):
    log, m = record(seed=seed)
    has_flow = [k for k, x in enumerate(m) if x.flow is not None]
    return {"t": log["t"], "vel_x": log["vel"][:, 0],
            "error": np.linalg.norm(dead_reckon(log, m) - log["pos"], axis=1),
            "flow_t": log["t"][has_flow], "flow_speed": np.array([flow_speed(m, k) for k in has_flow])}


def flow_speed(m, k) -> float:
    """Forward speed from one flow reading, the gyro and the last range reading. Treats the drone as level."""
    p = OWN_SENSORS
    height = next((x.range for x in reversed(m[max(k - RATE_HZ // p.range_hz, 0):k + 1]) if x.range is not None), CENTRE[2])
    pitch_rate = np.mean([x.gyro[1] for x in m[max(k + 1 - RATE_HZ // p.flow_hz, 0):k + 1]])
    return height * (m[k].flow[0] * p.flow_hz / p.flow_counts_per_rad + pitch_rate)


def plot(flights, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    ink, muted, blue, orange = "#191919", "#666666", "#257de0", "#f47230"
    plt.rcParams.update({"font.size": 10, "text.color": ink, "axes.labelcolor": muted, "xtick.color": muted,
                         "ytick.color": muted, "axes.edgecolor": "#cccccc"})
    fig, (top, low) = plt.subplots(2, 1, figsize=(8, 7), sharex=True, layout="constrained")
    fig.suptitle("Simulated sensors on the windy figure eight", x=0.01, ha="left", fontsize=12)
    f = flights[0]
    top.plot(f["flow_t"], f["flow_speed"], ".", ms=2.5, color=blue, alpha=0.5, label=f"single flow readings, {OWN_SENSORS.flow_hz} Hz")
    top.plot(f["t"], f["vel_x"], color=ink, lw=2, label="true speed")
    top.set_title("Forward speed (m/s), seed 0", loc="left", fontsize=10)
    top.legend(frameon=False, loc="upper right", bbox_to_anchor=(1, 1.15), ncols=2, markerscale=4)
    for flight in flights:
        low.plot(flight["t"], flight["error"], color=orange, lw=1.5)
    low.set_title(f"Position error with the IMU alone (m), one line for each of {len(flights)} seeds", loc="left", fontsize=10)
    low.set_xlabel("time (s)")
    low.set_ylim(0)
    low.set_xlim(0, DURATION)
    for ax in (top, low):
        ax.grid(color="#eeeeee", lw=0.8)
        ax.set_axisbelow(True)
        ax.spines[["top", "right"]].set_visible(False)
    fig.savefig(path, dpi=150, facecolor="white")
    plt.close(fig)


def main():
    OUT.mkdir(exist_ok=True)
    with ProcessPoolExecutor(len(SEEDS)) as pool:
        flights = list(pool.map(fly, SEEDS))
    print("IMU alone, position error in m")
    print("| Time | " + " | ".join(f"seed {s}" for s in SEEDS) + " |\n|---|" + "---|" * len(SEEDS))
    for t in (1, 5, 10, 20):
        print(f"| {t} s | " + " | ".join(f"{f['error'][t * RATE_HZ]:.2f}" for f in flights) + " |")
    f = flights[0]
    print(f"Speed from single flow readings, seed 0: {np.std(f['flow_speed'] - np.interp(f['flow_t'], f['t'], f['vel_x'])):.2f} m/s error")
    plot(flights, OUT / "sensors.png")


if __name__ == "__main__":
    main()
