"""Every part of our own drone: weight, place and size. Used by the 3D model and by sim/design_check.py.

Grams and millimetres here, because that is what kitchen scales and calipers say. Functions return SI units.
Body axes: x forward, y left, z up. The origin is the middle of the four motors, level with the top of the arms.
The frame itself is hardware/frame/frame.stl, in the same axes.
"""
from pathlib import Path

import numpy as np

FRAME = Path(__file__).parents[1] / "hardware" / "frame" / "frame.stl"
M, PROP = 40.0, 75.0  # mm: motor offset from the centre in x and y, propeller diameter
CORNERS = [(M, -M), (-M, -M), (-M, M), (M, M)]  # M1 front right, M2 back right, M3 back left, M4 front left

# name: grams, centre (x, y, z), size (x, y, z), where the weight comes from
PARTS = {
    **{f"motor {i}": (5.0, (x, y, 8), (8.5, 8.5, 20), "listing") for i, (x, y) in enumerate(CORNERS, 1)},
    **{f"propeller {i}": (0.6, (x, y, 21), (PROP, 8, 2), "ESTIMATE") for i, (x, y) in enumerate(CORNERS, 1)},
    "battery": (12.2, (0, 0, -5.1), (18, 58, 6.2), "Rotor Village"),
    "flow sensor": (1.5, (-19, 0, -6.05), (16, 21.6, 6.5), "MicoAir"),
    "circuit board": (4.6, (0, 0, 4.5), (50, 50, 1), "50 x 50 x 1 mm at 1.85 g/cm3"),
    # Top of the board 5.0 + socket 8.5 + plastic of the pin strip 2.5 = 16 mm up. That is level with the propellers.
    "ESP32": (3.0, (0, 0, 18.1), (21, 17.8, 4.2), "ESTIMATE, with pins"),
    "Wi-Fi antenna": (1.0, (31.15, 0, -7), (0.4, 30, 8), "ESTIMATE, comes with the ESP32, stands on the front wall"),
    "IMU": (0.1, (0, 0, 5.5), (4, 4, 0.9), "ESTIMATE, a bare chip under the ESP32"),
    "5 V supply": (0.4, (1.5, 18, 6.5), (9.5, 11.5, 3), "ESTIMATE, chip, inductor and capacitors"),
    "small parts and solder": (2.5, (0, 0, 6), (45, 45, 2), "ESTIMATE"),
    "plug, wires, sockets": (3.5, (0, -10, 5), (30, 30, 8), "ESTIMATE"),
    # These two are not boxes. The size is that of a box with the same inertia.
    "screws": (4.2, (0, 0, 3.1), (73, 73, 12), "4 steel M3 x 12, calculated"),
    "printed frame": (16.2, (-0.2, 0, -4.2), (96, 96, 20), "PrusaSlicer, PLA, limit 18 g"),
}
HOLES = 42.27 / 2  # mm: M3 holes, same square as the open xiao-s3-drone board, so either board fits the frame
CAMERA_TOP = 31.0  # mm: top of the ESP32 once the 15 mm tall camera version is in the same socket
LEG, GRIP_TOP = -12.0, 12.0  # mm: bottom and top of the four motor grips, which are also the legs
BORE = 8.5  # mm: motor hole in the frame. Set it to the ring of the fit gauge that holds a motor best, then rebuild
GRIP = BORE / 2 + 1.4  # mm: outer radius of a motor grip


def read_stl(path=FRAME) -> np.ndarray:
    """Triangles in mm, shape (n, 3, 3). Binary STL only."""
    raw = path.read_bytes()
    n = int.from_bytes(raw[80:84], "little")
    assert len(raw) == 84 + 50 * n, "not a binary STL"
    rows = np.frombuffer(raw, np.dtype([("normal", "<f4", 3), ("corners", "<f4", (3, 3)), ("extra", "<u2")]), n, 84)
    return rows["corners"].astype(float)


def mass_properties(parts=PARTS):
    """Mass in kg, centre of mass in m, and inertia about it in kg m^2. Every part is a solid box."""
    grams, centre, size = (np.array(v, float) for v in list(zip(*parts.values()))[:3])
    mass, centre, size = grams / 1000, centre / 1000, size / 1000
    middle = mass @ centre / mass.sum()
    spread = (centre - middle) ** 2 + size**2 / 12
    return mass.sum(), middle, mass @ (spread.sum(1, keepdims=True) - spread)
