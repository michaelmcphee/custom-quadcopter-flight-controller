"""Milestone 2 demo: PID and LQR fly the same windy figure eight side by side.

Run from the repo root:  python -m sim.path_demo
Writes out/path.mp4 (whole flight) and out/path.gif (last lap, so it loops). Nominal drone, seed 0,
the same flights as the plot from sim/path_benchmark.py.
"""
import subprocess
from concurrent.futures import ProcessPoolExecutor

import imageio.v2 as imageio
import imageio_ffmpeg
import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from control.path import CENTRE, HOLD, LAP, figure_eight
from control.pid import RATE_HZ
from sim.hover_demo import FONT, add_marker, camera
from sim.path_benchmark import CASES, COLORS, CONTROLLERS, DURATION, OUT, tracking_error
from sim.run import Imperfections, simulate
from sim.wind import Wind

NAMES = ("PID", "LQR")
FPS = 25
START = HOLD - 1  # s, when the video starts
PANE, INSET, STRIP = (640, 480), 200, 240  # pixels
TRAIL = 1.5  # s
ERROR_MAX = 5.0  # cm, top of the error trace
BACKGROUND, GREY = (20, 25, 32), (170, 180, 190)
TARGET = (1.0, 0.85, 0.2, 1)


def film(name):
    """Fly one controller. Returns its frames, the time of each frame, and the flight log."""
    frames, times, trail = [], [], []
    path = [figure_eight(t).pos for t in np.linspace(DURATION - LAP, DURATION, 90)]
    colour = [int(COLORS[name][i:i + 2], 16) / 255 for i in (1, 3, 5)]
    renderers = []

    def on_step(model, data, t):
        if t < START or round(t * RATE_HZ) % (RATE_HZ // FPS):
            return
        if not renderers:
            renderers.extend((mujoco.Renderer(model, PANE[1], PANE[0]), mujoco.Renderer(model, INSET, INSET)))
        wide, close = renderers
        target = figure_eight(t).pos
        trail.append(data.qpos[:3].copy())
        del trail[:-round(TRAIL * FPS)]

        wide.update_scene(data, camera((0, 0.55, 1.0), 2.75, 90, -42))
        for p in path:
            add_marker(wide.scene, mujoco.mjtGeom.mjGEOM_SPHERE, (0.006, 0, 0), p, (1, 1, 1, 0.6))
        for a, b in zip(trail, trail[1:]):
            line = add_marker(wide.scene, mujoco.mjtGeom.mjGEOM_CAPSULE, (0.01, 0.01, 0.01), a, (*colour, 1))
            mujoco.mjv_connector(line, mujoco.mjtGeom.mjGEOM_CAPSULE, 0.007, a, b)
        add_marker(wide.scene, mujoco.mjtGeom.mjGEOM_SPHERE, (0.02, 0, 0), target, TARGET)

        # The camera follows the target and not the drone, so the tracking error is what you see move.
        close.update_scene(data, camera(target, 0.45, 90, -89))
        add_marker(close.scene, mujoco.mjtGeom.mjGEOM_SPHERE, (0.006, 0, 0), target + [0, 0, 0.05], TARGET)
        frame = Image.fromarray(wide.render())
        frame.paste(Image.fromarray(close.render()), (PANE[0] - INSET - 12, 12))
        frames.append(np.asarray(frame))
        times.append(t)

    controller, reference = CONTROLLERS[name]
    log = simulate(controller(), reference, DURATION, CASES["nominal drone"], imperfections=Imperfections(),
                   seed=0, start=CENTRE, wind=Wind(), on_step=on_step)
    for r in renderers:
        r.close()
    return frames, times, log


def compose(films):
    """Panes side by side, with the error of both controllers drawn below as time passes."""
    big, small = (ImageFont.truetype(str(FONT), n) for n in (28, 18))
    width, height = 2 * PANE[0], PANE[1] + STRIP
    left, right, top, bottom = 70, width - 30, PANE[1] + 48, height - 34
    times = films[NAMES[0]][1]

    def x(t):
        return left + (t - START) / (DURATION - START) * (right - left)

    def y(cm):
        return bottom - cm / ERROR_MAX * (bottom - top)

    base = Image.new("RGB", (width, height), BACKGROUND)
    draw = ImageDraw.Draw(base)
    draw.text((left, PANE[1] + 12), "Distance from the target (cm)", font=small, fill="white")
    for cm in range(0, int(ERROR_MAX) + 1):
        draw.line((left, y(cm), right, y(cm)), fill=(50, 58, 68))
        if cm % 2 == 0:
            draw.text((left - 12, y(cm)), str(cm), font=small, fill=GREY, anchor="rm")
    for t in range(0, int(DURATION - HOLD) + 1, 2):
        draw.text((x(HOLD + t), bottom + 8), f"{t} s", font=small, fill=GREY, anchor="ma")

    lines = {}
    for i, name in enumerate(NAMES):
        log = films[name][2]
        error = 100 * np.linalg.norm(log["pos"] - log["ref"], axis=1)
        lines[name] = [(x(t), y(error[round(t * RATE_HZ)])) for t in times]
        rms = 100 * tracking_error(log).rms
        at = right - 440 + 230 * i
        draw.rectangle((at, PANE[1] + 19, at + 22, PANE[1] + 25), fill=COLORS[name])
        draw.text((at + 30, PANE[1] + 12), f"{name}: {rms:.1f} cm RMS", font=small, fill="white")

    for k, t in enumerate(times):
        image = base.copy()
        draw = ImageDraw.Draw(image)
        for i, name in enumerate(NAMES):
            x0 = i * PANE[0]
            image.paste(Image.fromarray(films[name][0][k]), (x0, 0))
            draw.rectangle((x0 + PANE[0] - INSET - 12, 12, x0 + PANE[0] - 12, 12 + INSET), outline="white", width=2)
            draw.text((x0 + PANE[0] - INSET - 4, INSET - 14), "close-up from above", font=small, fill="white")
            draw.rectangle((x0 + 12, 12, x0 + 112, 58), fill=BACKGROUND)
            draw.rectangle((x0 + 12, 12, x0 + 18, 58), fill=COLORS[name])
            draw.text((x0 + 30, 18), name, font=big, fill="white")
            if k:
                draw.line(lines[name][:k + 1], fill=COLORS[name], width=3, joint="curve")
        draw.line((PANE[0], 0, PANE[0], PANE[1]), fill=BACKGROUND, width=4)
        yield np.asarray(image)


def main():
    OUT.mkdir(exist_ok=True)
    with ProcessPoolExecutor(len(NAMES)) as pool:
        films = dict(zip(NAMES, pool.map(film, NAMES)))
    video, gif = OUT / "path.mp4", OUT / "path.gif"
    with imageio.get_writer(video, fps=FPS, codec="libx264", quality=8, macro_block_size=16) as writer:
        for frame in compose(films):
            writer.append_data(frame)
    subprocess.run([
        imageio_ffmpeg.get_ffmpeg_exe(), "-y", "-loglevel", "error", "-ss", str(DURATION - LAP - START), "-i", video,
        "-vf", "fps=12.5,scale=800:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=96[p];"
               "[b][p]paletteuse=dither=none:diff_mode=rectangle", gif], check=True)
    for name in NAMES:
        print(f"{name}: {100 * tracking_error(films[name][2]).rms:.2f} cm RMS")


if __name__ == "__main__":
    main()
