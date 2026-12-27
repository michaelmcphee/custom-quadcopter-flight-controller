"""Runs a controller against the simulated drone and records what happened. SI units, z up."""
from dataclasses import dataclass, replace

import mujoco
import numpy as np

from control.params import CRAZYFLIE, QuadParams
from control.pid import RATE_HZ, Reference, State
from sim.plant import REST_HEIGHT, build_model
from sim.wind import Wind, drag_force


@dataclass(frozen=True)
class Push:
    start: float  # s
    duration: float  # s
    force: tuple[float, float, float]  # N, world frame, at the centre of mass

    def at(self, t: float) -> np.ndarray:
        # The small offset keeps float rounding from adding or dropping a step.
        on = self.start - 1e-6 <= t < self.start + self.duration - 1e-6
        return np.array(self.force) if on else np.zeros(3)


@dataclass(frozen=True)
class Imperfections:
    """Everything here is an ESTIMATE, not a measurement. White noise, standard deviations.

    Milestone 3 replaces this with real sensor models.
    """
    pos: float = 0.005  # m
    vel: float = 0.02  # m/s
    angle: float = 0.005  # rad
    omega: float = 0.05  # rad/s, includes motor vibration
    delay_steps: int = 2  # controller steps of 2 ms between measuring and acting
    motor_gain: tuple[float, ...] = (0.95, 1.05, 1.0, 1.0)  # thrust error per motor


# Drones that differ from the one the controllers were designed for.
CASES = {
    "nominal drone": CRAZYFLIE,
    "mass +20%": replace(CRAZYFLIE, mass=1.2 * CRAZYFLIE.mass),
    "mass -20%": replace(CRAZYFLIE, mass=0.8 * CRAZYFLIE.mass),
    "motor lag +20%": replace(CRAZYFLIE, motor_tau=1.2 * CRAZYFLIE.motor_tau),
    "inertia +45%": replace(CRAZYFLIE, inertia=tuple(1.45 * np.array(CRAZYFLIE.inertia))),  # Menagerie's value
}


def simulate(controller, reference, duration, plant: QuadParams = CRAZYFLIE, pushes: tuple[Push, ...] = (),
             imperfections: Imperfections | None = None, seed=0, start=(0, 0, REST_HEIGHT), on_step=None,
             wind: Wind | None = None):
    """`reference` maps time to Reference. `on_step(model, data, t)` runs once per controller step.

    Rotor drag is only modelled when `wind` is given. For drag in still air, pass zero mean and gust.
    """
    model = build_model(plant)
    data = mujoco.MjData(model)
    data.qpos[:3] = start
    if start[2] > REST_HEIGHT:  # already flying
        data.act[:] = data.ctrl[:] = plant.hover_thrust
    controller.reset()
    substeps = round(1 / RATE_HZ / model.opt.timestep)
    rng = np.random.default_rng(seed)
    imp = imperfections
    gain = np.array(imp.motor_gain) if imp else np.ones(4)
    queue = [data.ctrl.copy()] * (imp.delay_steps if imp else 0)
    body = model.body("quad").id
    log = {k: [] for k in ("t", "pos", "vel", "quat", "omega", "motors", "ref", "push", "wind")}
    steps = round(duration * RATE_HZ)
    air = wind.series(steps, 1 / RATE_HZ, seed) if wind else np.zeros((steps, 3))

    for k in range(steps):
        t = k / RATE_HZ
        mujoco.mj_forward(model, data)
        ref: Reference = reference(t)
        s = State(data.qpos[:3].copy(), data.qvel[:3].copy(), data.qpos[3:7].copy(), data.qvel[3:6].copy())
        force = sum((p.at(t) for p in pushes), np.zeros(3))
        for key, value in zip(log, (t, s.pos, s.vel, s.quat, s.omega, data.act.copy(), ref.pos, force, air[k])):
            log[key].append(value)
        if on_step:
            on_step(model, data, t)
        if imp:
            s = State(s.pos + rng.normal(0, imp.pos, 3), s.vel + rng.normal(0, imp.vel, 3),
                      s.quat.copy(), s.omega + rng.normal(0, imp.omega, 3))
            mujoco.mju_quatIntegrate(s.quat, rng.normal(0, imp.angle, 3), 1.0)
        queue.append(controller.update(s, ref))
        data.ctrl[:] = np.clip(queue.pop(0) * gain, 0, plant.thrust_max)
        if wind:
            force = force + drag_force(plant, data.xmat[body].reshape(3, 3), data.qvel[:3], air[k])
        data.xfrc_applied[body, :3] = force
        mujoco.mj_step(model, data, substeps)
    return {k: np.array(v) for k, v in log.items()}


def step_metrics(t, y, start, target, band):
    """Overshoot (fraction of the step), settling time into +-band, and RMS error over the last second."""
    size = target - start
    overshoot = max(0.0, np.max((y - target) * np.sign(size)) / abs(size))
    outside = np.flatnonzero(np.abs(y - target) > band)
    settling = 0.0 if len(outside) == 0 else (t[outside[-1] + 1] - t[0] if outside[-1] + 1 < len(t) else np.inf)
    rms = np.sqrt(np.mean((y[t > t[-1] - 1.0] - target) ** 2))
    return overshoot, settling, rms
