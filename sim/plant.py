"""Builds the simulated drone from sim/quad.xml, a parameter set, and the shape in sim/parts.py."""
from pathlib import Path

import mujoco
import numpy as np

from control.params import GRAVITY, OWN_DRONE, QuadParams
from sim.parts import CORNERS, LEG, PARTS, PROP, M, mass_properties

XML = Path(__file__).with_name("quad.xml")
# The body origin is the centre of mass. Sideways it is within 1 mm of the middle of the motors, which we ignore.
CENTRE_HEIGHT = 1000 * mass_properties()[1][2]  # mm above the frame deck
REST_HEIGHT = (CENTRE_HEIGHT - LEG) / 1000  # m, body origin height when the legs stand on the floor
GRIP = 5.8  # mm, outer radius of a motor grip

GREY, DARK = (0.75, 0.75, 0.73, 1), (0.25, 0.25, 0.27, 1)
COLORS = {"battery": (0.93, 0.72, 0.25, 1), "flow sensor": (0.45, 0.7, 0.53, 1), "circuit board": (0.1, 0.35, 0.2, 1),
          "ESP32": (0.16, 0.47, 0.84, 1), "IMU": (0.11, 0.69, 0.48, 1), "5 V supply": (0.93, 0.63, 0, 1)}


def add_shape(body):
    """Looks only. Weight and collisions do not come from these shapes."""
    box, cylinder = mujoco.mjtGeom.mjGEOM_BOX, mujoco.mjtGeom.mjGEOM_CYLINDER

    def add(kind, centre, size, rgba, turn=0.0):
        """Half sizes, as MuJoCo wants them. `turn` is an angle about z in rad."""
        place = np.array(centre, float) - [0, 0, CENTRE_HEIGHT]
        body.add_geom(type=kind, pos=place / 1000, size=np.array(size, float) / 1000, rgba=rgba,
                      quat=[np.cos(turn / 2), 0, 0, np.sin(turn / 2)], contype=0, conaffinity=0, group=2)

    for name, color in COLORS.items():
        _, centre, size, _ = PARTS[name]
        add(box, centre, np.array(size) / 2, color)
    for turn in (np.pi / 4, -np.pi / 4):
        add(box, (0, 0, -1), (M * np.sqrt(2), 4, 1), GREY, turn)  # two crossed arms
    add(box, (0, 0, -1), (25, 25, 0.9), GREY)  # deck
    for i, (x, y) in enumerate(CORNERS):
        add(cylinder, (x, y, (14 + LEG) / 2), (GRIP, (14 - LEG) / 2, 0), GREY)
        add(cylinder, (x, y, 16), (4.25, 4, 0), DARK)  # top of the motor
        add(cylinder, (x, y, 21), (PROP / 2, 0.3, 0), (0.6, 0.65, 0.7, 0.25))  # turning propeller
        # Orange in front, dark at the back, so the direction is visible in a video.
        add(box, (x, y, 21.5), (PROP / 2, 3, 0.6), (0.95, 0.4, 0.15, 1) if x > 0 else DARK, turn=0.6 + i)


def build_model(p: QuadParams = OWN_DRONE) -> mujoco.MjModel:
    spec = mujoco.MjSpec.from_file(str(XML))
    spec.option.gravity = [0, 0, -GRAVITY]
    body = spec.body("quad")
    body.mass = p.mass
    body.inertia = p.inertia
    # One box from the legs to the propellers, for contact with the floor.
    top = 22 - CENTRE_HEIGHT  # mm
    hull, low = spec.geom("hull"), -1000 * REST_HEIGHT
    hull.size = np.array([M + GRIP, M + GRIP, (top - low) / 2]) / 1000
    hull.pos = [0, 0, (top + low) / 2000]
    add_shape(body)
    for i, ((x, y), sign) in enumerate(zip(p.rotor_xy, p.yaw_sign), start=1):
        # Rotor height does not change the wrench, because thrust is along body z.
        spec.site(f"m{i}").pos = [x, y, 0]
        motor = spec.actuator(f"m{i}")
        motor.gear = [0, 0, 1, 0, 0, sign * p.torque_per_thrust]
        motor.dynprm[0] = p.motor_tau
        motor.ctrlrange = [0, p.thrust_max]
    return spec.compile()
