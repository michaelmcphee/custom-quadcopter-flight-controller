"""Checks the design of our own drone on paper. Prints a table and draws the layout.

Run from the repo root:  python -m sim.design_check
Writes out/layout.png. The numbers feed docs/DESIGN.md and OWN_DRONE in control/params.py.
Whether it also flies is checked by sim/flight_benchmark.py. Grams and millimetres, see sim/parts.py.
"""
from itertools import product
from pathlib import Path

import numpy as np

from sim.parts import CAMERA_TOP, CORNERS, GRIP, GRIP_TOP, HOLES, PARTS, PROP, M, mass_properties, read_stl

OUT = Path(__file__).parents[1] / "out"
# [NBM] in control/params.py, read off the graph by eye. Volts, grams, watts for one motor.
VOLTS, THRUST, POWER = np.array([
    (2.0, 13.2, 2.4), (2.5, 17.5, 4.1), (3.0, 24.0, 6.3), (3.5, 30.0, 9.0), (4.2, 38.5, 13.7)]).T
BATTERY_WH = 0.530 * 3.8  # Ah on the label, nominal volts of a high-voltage cell
USABLE = 0.8  # ESTIMATE, leaves some charge to protect the battery
# W from the battery: 0.1 A each for the ESP32 with Wi-Fi (Seeed) and the flow sensor (MicoAir), at 5 V, 88 % booster
ELECTRONICS_W = 0.2 * 5 / 0.88
# Ohm between the battery cell and a motor. All ESTIMATE, except the 27 mohm of the switch (IRLML6244 datasheet, most at 2.5 V)
SHARED_OHM = 0.030  # cell 15, plug 4, leads 5, protection transistor 6 mohm. Carries all four motors
# Copper of our board, there and back, with all four motors on. Worst motor of hardware/board/copper.py, rounded up
BOARD_OHM = 0.010
MOTOR_OHM = 0.053 + BOARD_OHM  # switch 27, two 60 mm wires of 28 AWG 26 mohm. Carries one motor


def propeller_gap(part: str) -> float:
    """Smallest horizontal distance in mm from a part to a propeller tip circle. Negative means below or in it."""
    _, (x, y, _), (sx, sy, _), _ = PARTS[part]
    corners = product((x - sx / 2, x + sx / 2), (y - sy / 2, y + sy / 2))
    return min(np.hypot(cx - mx, cy - my) for cx, cy in corners for mx, my in CORNERS) - PROP / 2


def covered_fraction() -> float:
    """Part of a propeller disc that has the circuit board or the battery right below it."""
    x, y = np.meshgrid(*[np.linspace(M - PROP / 2, M + PROP / 2, 1000)] * 2)
    disc = np.hypot(x - M, y - M) < PROP / 2
    battery = PARTS["battery"][2]
    below = ((x < 25) & (y < 25)) | ((x < battery[0] / 2) & (y < battery[1] / 2))
    return float((below & disc).sum() / disc.sum())


def full_throttle(cell_volts: float) -> tuple[float, float]:
    """Volts at the motors and grams of thrust with all four full on. The battery sags under that load."""
    volts = cell_volts
    for _ in range(100):  # settles to well under 1 mV
        amps = np.interp(volts, VOLTS, POWER / VOLTS)
        lost = SHARED_OHM * (4 * amps + ELECTRONICS_W / cell_volts) + MOTOR_OHM * amps
        volts += 0.3 * (cell_volts - lost - volts)
    return float(volts), 4 * float(np.interp(volts, VOLTS, THRUST))


def paper_table() -> str:
    mass, middle, inertia = mass_properties()
    hover = 1000 * mass / 4
    hover_w = 4 * np.interp(hover, THRUST, POWER) + ELECTRONICS_W
    rows = [
        ("Mass", f"{1000 * mass:.1f} g"),
        ("Centre of mass from the middle, x y z", " ".join(f"{1000 * v:+.1f}" for v in middle) + " mm"),
        ("Inertia, roll pitch yaw", " ".join(f"{1e6 * v:.0f}" for v in inertia) + " e-6 kg m^2"),
        ("Total thrust with 3.5 V to 4.2 V at the motors", f"{4 * THRUST[3]:.0f} to {4 * THRUST[4]:.0f} g"),
        *((f"Full throttle on a {v} V battery: volts at the motors, thrust, thrust to weight",
           "{:.2f} V, {:.0f} g, {:.2f}".format(*full_throttle(v), full_throttle(v)[1] / (4 * hover))) for v in (4.2, 3.8, 3.5)),
        ("Hover, per motor", f"{hover:.1f} g"),
        ("Hover power, with electronics", f"{hover_w:.1f} W"),
        ("Hover current from the battery at 3.8 V", f"{hover_w / 3.8:.1f} A"),
        ("Most current, all motors at 4.2 V", f"{4 * POWER[4] / 4.2 + ELECTRONICS_W / 4.2:.1f} A"),
        ("Hover time", f"{60 * USABLE * BATTERY_WH / hover_w:.1f} min"),
        ("Gap between propeller tips", f"{2 * M - PROP:.0f} mm"),
        ("Gap from the ESP32 to the propellers, sideways", f"{propeller_gap('ESP32'):.1f} mm"),
        ("Propeller disc above the board or battery", f"{100 * covered_fraction():.0f} %"),
    ]
    return "\n".join(["| On paper | |", "|---|---|"] + [f"| {a} | {b} |" for a, b in rows])


def draw_layout(path):
    """Top and side view to scale, in mm."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.collections import PolyCollection
    from matplotlib.patches import Circle, Rectangle

    ink, muted, frame = "#0b0b0b", "#52514e", "#c9c8c2"
    colors = {"battery": "#f3d28a", "flow sensor": "#b9d8c2", "circuit board": "#dfe9f7", "ESP32": "#2a78d6",
              "IMU": "#1baf7a", "5 V supply": "#eda100", "Wi-Fi antenna": "#b7a6e0"}
    fig, (top, side) = plt.subplots(2, 1, figsize=(9, 12.4), height_ratios=[3.1, 1], facecolor="white")

    def box(ax, part, axes, label=None, color=ink, **style):
        _, centre, size, _ = PARTS[part]
        (u, v), (su, sv) = [centre[a] for a in axes], [size[a] for a in axes]
        u, su = (-u, su) if axes[0] == 1 else (u, su)
        ax.add_patch(Rectangle((u - su / 2, v - sv / 2), su, sv, **{"fc": colors.get(part, frame), "ec": ink, "lw": 1} | style))
        if label:
            ax.text(u, v, label, ha="center", va="center", color=color, fontsize=10, zorder=8)

    # Top view: right of the drone is right on the page, front is up. The frame is the real print file.
    mesh = read_stl()
    for ax, flat in ((top, mesh[..., [1, 0]] * (-1, 1)), (side, mesh[..., [0, 2]])):
        ax.add_collection(PolyCollection(flat, fc=frame, ec=frame, lw=0.3, zorder=0))
    flip = (1, 0)
    box(top, "battery", flip, ls="--", zorder=1)
    box(top, "flow sensor", flip, ls="--", zorder=1)
    box(top, "circuit board", flip, zorder=2, alpha=0.85)
    box(top, "Wi-Fi antenna", flip, zorder=3, ec=colors["Wi-Fi antenna"], lw=3)
    box(top, "ESP32", flip, zorder=4)
    top.text(0, 6, "ESP32", ha="center", va="center", color="white", fontsize=10, zorder=8)
    box(top, "IMU", flip, ls="--", zorder=5)
    box(top, "5 V supply", flip, "5 V", zorder=4)
    top.text(17, 0, "battery\nplug,\ncapacitors", ha="center", va="center", fontsize=9, color=muted, zorder=5)
    for x, y in product((-HOLES, HOLES), repeat=2):
        top.add_patch(Circle((x, y), 2.0, fc="white", ec=ink, zorder=5))
    names = ["M1 front right\ncounterclockwise", "M2 back right\nclockwise",
             "M3 back left\ncounterclockwise", "M4 front left\nclockwise"]
    for name, (x, y) in zip(names, CORNERS):
        u = -y
        top.add_patch(Circle((u, x), PROP / 2, fc="none", ec=muted, lw=1.2, ls=":", zorder=6))
        top.add_patch(Circle((u, x), GRIP, fc=frame, ec=ink, zorder=6))
        top.add_patch(Circle((u, x), 4.25, fc="#898781", ec=ink, zorder=6))
        top.text(u * 1.12, x + 20 * np.sign(x), name, ha="center", va="center", fontsize=10, color=ink, zorder=7)
        # Motor switch and diode, between the hole and the middle
        top.add_patch(Rectangle((np.sign(u) * 18.5 - 6, np.sign(x) * 14.2 - 3), 12, 6, fc="#e6b8ab", ec=ink, zorder=4))
        top.text(np.sign(u) * 18.5, np.sign(x) * 14.2, "switch", ha="center", va="center", fontsize=8, zorder=5)
    for text, tip, place in (("battery", (-28, 6), (-62, 7)), ("flow and range\nsensor", (-6, -26), (-14, -52)),
                             ("IMU, under\nthe ESP32", (0.5, -2), (15, -52)), ("Wi-Fi antenna", (0, 31.5), (0, 42))):
        top.annotate(text, tip, place, fontsize=10, color=ink, ha="center", va="center", zorder=8,
                     bbox={"fc": "white", "ec": "none", "pad": 2}, arrowprops={"arrowstyle": "-", "color": ink})
    top.annotate("", (0, 68), (0, 54), arrowprops={"arrowstyle": "-|>", "color": ink, "lw": 1.5})
    top.text(0, 70, "front (x)", ha="center", fontsize=10, color=ink)
    top.plot([-40, 40], [-84, -84], color=muted, lw=1)
    top.text(0, -82, "80 mm between motors, 155 mm across the propellers", ha="center", va="bottom", fontsize=10, color=muted)
    top.set(xlim=(-86, 86), ylim=(-88, 82), title="Top view. Dashed parts are hidden underneath, dotted circles are propellers")

    # Side view from the right: front is to the right.
    for x in (-M, M):
        side.add_patch(Rectangle((x - 4.25, GRIP_TOP), 8.5, 18 - GRIP_TOP, fc="#898781", ec=ink))
        side.add_patch(Rectangle((x - PROP / 2, 20), PROP, 2, fc="#898781", ec=ink))
    for part, label in (("battery", "battery"), ("flow sensor", "flow"), ("circuit board", None), ("ESP32", None), ("IMU", None)):
        box(side, part, (0, 2), label)
    _, (x, _, z), (sx, _, sz), _ = PARTS["ESP32"]
    side.add_patch(Rectangle((x - sx / 2, z + sz / 2), sx, CAMERA_TOP - z - sz / 2, fc="none", ec=muted, ls="--"))
    side.annotate("camera version, later", (x + 6, CAMERA_TOP), (24, 32), fontsize=9, color=muted,
                  arrowprops={"arrowstyle": "-", "color": muted})
    side.annotate("ESP32 on sockets,\nbetween the propellers", (x - 6, z), (-44, 31), fontsize=9, color=ink, arrowprops={"arrowstyle": "-", "color": ink})
    side.set(xlim=(-86, 86), ylim=(-16, 37), title="Side view, front to the right")
    for ax in (top, side):
        ax.set_aspect("equal")
        ax.axis("off")
        ax.title.set(fontsize=12, color=ink)
    fig.tight_layout()
    path.parent.mkdir(exist_ok=True)
    fig.savefig(path, dpi=130)


if __name__ == "__main__":
    print(paper_table())
    draw_layout(OUT / "layout.png")
