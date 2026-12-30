"""Milestone 1 demo: take off, hover at 1 m, survive two pushes. Writes a video and a plot to out/.

Run from the repo root:  python -m sim.hover_demo
Uses the noisy, delayed, uneven-motor case from sim/run.py, not the ideal one.
"""
from pathlib import Path

import imageio.v2 as imageio
import matplotlib
import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from control.params import OWN_DRONE
from control.pid import RATE_HZ, CascadedPID, Reference
from sim.run import Imperfections, Push, simulate

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

OUT = Path(__file__).parents[1] / "out"
FPS = 50
DURATION = 13.0
TARGET = np.array([0.0, 0.0, 1.0])
PUSHES = (Push(5.0, 0.1, (0.0, 0.7, 0.0)), Push(9.0, 0.1, (0.35, -0.6, 0.0)))
SHOW_PUSH = 0.5  # s, how long the arrow stays on screen. The push itself lasts 0.1 s.
FONT = Path(matplotlib.get_data_path()) / "fonts/ttf/DejaVuSans.ttf"


def camera(lookat, distance, azimuth, elevation):
    cam = mujoco.MjvCamera()
    cam.lookat[:], cam.distance, cam.azimuth, cam.elevation = lookat, distance, azimuth, elevation
    return cam


def add_marker(scene, kind, size, pos, rgba):
    geom = scene.geoms[scene.ngeom]
    mujoco.mjv_initGeom(geom, kind, np.array(size, float), np.array(pos, float), np.eye(3).ravel(), np.array(rgba, np.float32))
    scene.ngeom += 1
    return geom


class Recorder:
    def __init__(self, path):
        self.path = path
        self.main = self.close = None
        self.writer = imageio.get_writer(path, fps=FPS, codec="libx264", quality=8, macro_block_size=16)
        self.big, self.small = (ImageFont.truetype(str(FONT), n) for n in (30, 20))

    def __call__(self, model, data, t):
        if round(t * RATE_HZ) % (RATE_HZ // FPS):
            return
        if self.main is None:
            self.main = mujoco.Renderer(model, 720, 1280)
            self.close = mujoco.Renderer(model, 288, 384)
        pos = data.qpos[:3]
        self.main.update_scene(data, camera((0, 0, 0.62), 1.55, 180, -8))
        scene = self.main.scene
        add_marker(scene, mujoco.mjtGeom.mjGEOM_SPHERE, (0.012, 0, 0), TARGET, (0.1, 0.9, 0.4, 0.6))
        add_marker(scene, mujoco.mjtGeom.mjGEOM_CYLINDER, (0.002, 0.5, 0), (0, 0, 0.5), (0.1, 0.9, 0.4, 0.7))
        active = next((p for p in PUSHES if p.start <= t < p.start + SHOW_PUSH), None)
        if active:
            force = np.array(active.force)
            tail = pos - 0.1 * force / np.linalg.norm(force)
            arrow = add_marker(scene, mujoco.mjtGeom.mjGEOM_ARROW, (0.01, 0.01, 0.01), pos, (1, 0.35, 0.1, 1))
            mujoco.mjv_connector(arrow, mujoco.mjtGeom.mjGEOM_ARROW, 0.012, tail - 0.35 * force, tail)
            arrow.size[2] *= 2  # MuJoCo draws arrows at half the connector length

        self.close.update_scene(data, camera(pos, 0.4, 215, -25))
        frame = Image.fromarray(self.main.render())
        inset = Image.fromarray(self.close.render())
        frame.paste(inset, (1280 - 384 - 20, 720 - 288 - 20))
        draw = ImageDraw.Draw(frame)
        draw.rectangle((875, 411, 1260, 700), outline="white", width=2)
        draw.rectangle((20, 20, 400, 128), fill=(20, 25, 32))
        error = np.linalg.norm(pos - TARGET)
        draw.text((36, 28), f"t = {t:5.2f} s", font=self.big, fill="white")
        draw.text((36, 68), f"height {pos[2]:.2f} m   error {100 * error:.1f} cm", font=self.small, fill="white")
        if active:
            impulse = np.linalg.norm(active.force) * active.duration
            draw.text((36, 96), f"PUSH {impulse:.3f} N s", font=self.small, fill=(255, 150, 90))
        else:
            draw.text((36, 96), "cascaded PID, noisy sensors", font=self.small, fill=(170, 180, 190))
        self.writer.append_data(np.asarray(frame))

    def finish(self):
        self.writer.close()
        self.main.close()
        self.close.close()


def plot(log, path):
    ink, muted = "#191919", "#666666"
    blue, orange, aqua = "#257de0", "#f47230", "#00b894"
    plt.rcParams.update({"font.size": 10, "text.color": ink, "axes.labelcolor": muted, "xtick.color": muted,
                         "ytick.color": muted, "axes.edgecolor": "#cccccc"})
    t, pos, motors = log["t"], log["pos"], log["motors"]
    fig, axes = plt.subplots(3, 1, figsize=(9, 8), sharex=True, layout="constrained")
    fig.suptitle("Simulated hover at 1 m with two pushes: noisy sensors, 4 ms delay, uneven motors",
                 x=0.01, ha="left", fontsize=12)
    axes[0].axhline(1.0, color=muted, lw=1, ls="--")
    axes[0].text(DURATION, 0.96, "target", ha="right", va="top", color=muted)
    axes[0].plot(t, pos[:, 2], color=blue, lw=2)
    axes[0].set_title("Height (m)", loc="left", fontsize=10)
    axes[0].set_ylim(0, 1.2)
    axes[1].plot(t, 100 * pos[:, 0], color=orange, lw=2, label="x, forward")
    axes[1].plot(t, 100 * pos[:, 1], color=aqua, lw=2, label="y, left")
    axes[1].set_title("Sideways position (cm)", loc="left", fontsize=10)
    axes[1].legend(frameon=False, loc="upper left", ncols=2)
    axes[2].fill_between(t, 1000 * motors.min(1), 1000 * motors.max(1), color=blue, alpha=0.8, lw=0)
    axes[2].axhline(1000 * OWN_DRONE.thrust_max, color=muted, lw=1, ls="--")
    axes[2].text(DURATION, 1000 * OWN_DRONE.thrust_max - 8, "motor limit", ha="right", va="top", color=muted)
    axes[2].set_title("Motor thrust, lowest to highest of the four (mN)", loc="left", fontsize=10)
    axes[2].set_ylim(0, 1080 * OWN_DRONE.thrust_max)
    axes[2].set_xlabel("time (s)")
    for ax in axes:
        for p in PUSHES:
            ax.axvspan(p.start, p.start + p.duration, color="#cccccc", lw=0)
        ax.grid(axis="y", color="#eeeeee", lw=0.8)
        ax.set_axisbelow(True)
        ax.spines[["top", "right"]].set_visible(False)
        ax.set_xlim(0, DURATION)
    for p in PUSHES:
        axes[0].text(p.start + 0.18, 0.08, "push", color=muted)
    fig.savefig(path, dpi=150, facecolor="white")
    plt.close(fig)


def main():
    OUT.mkdir(exist_ok=True)
    recorder = Recorder(OUT / "hover.mp4")
    log = simulate(CascadedPID(), lambda t: Reference(TARGET), DURATION, pushes=PUSHES,
                   imperfections=Imperfections(), on_step=recorder)
    recorder.finish()
    plot(log, OUT / "hover.png")
    t, distance = log["t"], np.linalg.norm(log["pos"] - TARGET, axis=1)
    hover = (t >= 4) & (t < 5)
    print(f"hover RMS error, 4 to 5 s: {100 * np.sqrt(np.mean(distance[hover] ** 2)):.2f} cm")
    for i, p in enumerate(PUSHES):
        end = PUSHES[i + 1].start if i + 1 < len(PUSHES) else DURATION
        d = distance[(t >= p.start) & (t < end)]
        print(f"push {i + 1}: largest error {100 * d.max():.1f} cm, back within 5 cm after "
              f"{np.flatnonzero(d > 0.05)[-1] / RATE_HZ:.2f} s")


if __name__ == "__main__":
    main()
