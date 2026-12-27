"""Builds the simulated drone from sim/quad.xml and a parameter set."""
from pathlib import Path

import mujoco

from control.params import CRAZYFLIE, GRAVITY, QuadParams

XML = Path(__file__).with_name("quad.xml")
REST_HEIGHT = 0.014  # m, body origin height when the collision box in quad.xml sits on the floor


def build_model(p: QuadParams = CRAZYFLIE) -> mujoco.MjModel:
    spec = mujoco.MjSpec.from_file(str(XML))
    spec.option.gravity = [0, 0, -GRAVITY]
    body = spec.body("quad")
    body.mass = p.mass
    body.inertia = p.inertia
    for i, ((x, y), sign) in enumerate(zip(p.rotor_xy, p.yaw_sign), start=1):
        # Rotor height does not change the wrench, because thrust is along body z.
        spec.site(f"m{i}").pos = [x, y, 0]
        motor = spec.actuator(f"m{i}")
        motor.gear = [0, 0, 1, 0, 0, sign * p.torque_per_thrust]
        motor.dynprm[0] = p.motor_tau
        motor.ctrlrange = [0, p.thrust_max]
    return spec.compile()
