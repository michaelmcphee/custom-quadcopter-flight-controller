"""Controllers that fly on an estimator instead of the true state."""
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from itertools import product

import numpy as np
import pytest

from control.ekf import EKF
from control.params import OWN_SENSORS as SENSORS
from control.path import CENTRE
from control.pid import RATE_HZ, CascadedPID, Reference, State
from sim.flight_benchmark import CONTROLLERS, EKF_LIMITS, LIMITS, fly, measure, rough_flights
from sim.path_benchmark import WORKERS
from sim.run import CASES, Imperfections, simulate
from sim.sensors import IDEAL


def hover(t):
    return Reference(CENTRE)


class Fake:
    """Always returns the same made-up state, and remembers what it was given."""
    answer = State(np.array([0.1, 0.2, 0.9]), np.array([0.3, 0, 0]), np.array([1.0, 0, 0, 0]), np.array([0, 0.4, 0]))

    def __init__(self):
        self.starts, self.seen = [], []

    def start(self, state):
        self.starts.append(state)

    def update(self, measurement):
        self.seen.append(measurement)
        return self.answer


class Listener(CascadedPID):
    """A PID that remembers every state it was given."""
    def reset(self):
        super().reset()
        self.given = []

    def update(self, s, ref):
        self.given.append(s)
        return super().update(s, ref)


def test_controller_gets_the_estimate_and_the_log_keeps_both():
    fake, controller = Fake(), Listener()
    log = simulate(controller, hover, 0.1, imperfections=Imperfections(), start=CENTRE, estimator=fake)
    steps = round(0.1 * RATE_HZ)
    assert len(fake.starts) == 1 and len(fake.seen) == len(controller.given) == steps
    for key in ("pos", "vel", "quat", "omega"):
        answer = getattr(Fake.answer, key)
        assert all(np.array_equal(getattr(s, key), answer) for s in controller.given)
        assert np.array_equal(log["est_" + key], np.tile(answer, (steps, 1)))
    assert np.allclose(log["pos"][0], CENTRE)  # the truth is still the truth


def test_estimator_starts_close_but_not_exact():
    a, b, c = Fake(), Fake(), Fake()
    for fake, seed in ((a, 1), (b, 1), (c, 2)):
        simulate(CascadedPID(), hover, 0.01, start=CENTRE, estimator=fake, seed=seed)
    error = a.starts[0].pos - CENTRE
    assert 0 < np.abs(error).max() < 0.03
    assert np.array_equal(a.starts[0].pos, b.starts[0].pos) and not np.array_equal(a.starts[0].pos, c.starts[0].pos)
    assert np.array_equal(a.seen[0].gyro, b.seen[0].gyro) and not np.array_equal(a.seen[0].gyro, c.seen[0].gyro)


def test_stand_in_noise_is_off_but_delay_and_uneven_motors_stay():
    def fly(**changes):
        return simulate(CascadedPID(), hover, 0.5, imperfections=Imperfections(**changes), start=CENTRE, estimator=EKF())
    normal = fly()
    assert np.array_equal(normal["pos"], fly(pos=9, vel=9, angle=9, omega=9)["pos"])
    assert not np.array_equal(normal["pos"], fly(delay_steps=5)["pos"])
    assert not np.array_equal(normal["pos"], fly(motor_gain=(1, 1, 1, 1))["pos"])


def test_no_estimator_adds_nothing_to_the_log():
    assert not any(k.startswith("est_") for k in simulate(CascadedPID(), hover, 0.01, start=CENTRE))


@pytest.mark.parametrize("name", CONTROLLERS)
def test_hovers_on_the_ekf(name):
    """Starts in the air. Noise, delay and uneven motors are on. Sideways drift is expected, so only a loose limit."""
    log = simulate(CONTROLLERS[name](), hover, 6, imperfections=Imperfections(), start=CENTRE, estimator=EKF())
    settled = log["t"] > 4
    assert np.abs(log["pos"][settled, 2] - 1).max() < 0.02  # m
    assert np.linalg.norm(log["pos"][:, :2], axis=1).max() < 0.5  # m
    assert np.sqrt(np.mean((log["est_vel"] - log["vel"]) ** 2, axis=0)).max() < 0.10  # m/s, same limit as listening


# The rough flight: takeoff from the floor, a push, a side step

# Known failures, not fixed and not hidden. Flow noise makes the position estimate jitter by about 4 cm per
# sqrt(s) on each axis, and the drone follows it. See docs/DECISIONS.md, 2026-12-29.
TOO_NOISY = ("side step settling", "side step rms", "push recovery", "hover rms")


@pytest.fixture(scope="module")
def flights():
    return rough_flights(["EKF"])


@pytest.mark.parametrize("name", CONTROLLERS)
@pytest.mark.parametrize("key", [
    pytest.param(k, marks=pytest.mark.xfail(strict=True, reason="flow noise")) if k in TOO_NOISY else k
    for k in LIMITS | EKF_LIMITS])
def test_rough_flight_on_the_ekf(name, key, flights):
    """Worst of all drones and seeds."""
    worst = max(result[key] for run, result in flights.items() if run[0] == name)
    assert worst < (LIMITS | EKF_LIMITS)[key]


# Clean readings for a filter that still expects the normal noise, so its gains stay within about 1 percent.
# The flow counts are 1000 times finer. With whole counts and no noise, a drift below 0.1 m/s reads as zero.
FINE = SENSORS.flow_counts_per_rad * 1000
EXPECTS_NOISE = replace(SENSORS, flow_counts_per_rad=FINE, flow_noise=SENSORS.flow_noise * 1000, flow_max=np.inf)
CLEAN = replace(IDEAL, flow_counts_per_rad=FINE, flow_max=np.inf)


def clean_flight(run):
    return measure(fly(*run, 0, EKF(EXPECTS_NOISE), CLEAN))


@pytest.fixture(scope="module")
def clean_flights():
    runs = list(product(CONTROLLERS, CASES))
    with ProcessPoolExecutor(WORKERS) as pool:
        return dict(zip(runs, pool.map(clean_flight, runs)))


@pytest.mark.parametrize("name", CONTROLLERS)
@pytest.mark.parametrize("case", CASES)
def test_filter_and_controller_are_stable_together(name, case, clean_flights):
    """Without noise every limit must hold. So the known failures above are noise, not a loop that oscillates."""
    result = clean_flights[name, case]
    assert not {k: result[k] for k, limit in (LIMITS | EKF_LIMITS).items() if not result[k] < limit}
    assert result["hover rms"] < 0.01
