"""The shared path test: reference, wind, and the PID baseline and the LQR against it.

The limits were fixed before the first PID run. The LQR gets them unchanged.
"""
import numpy as np
import pytest

from control.params import OWN_DRONE as P
from control.path import CENTRE, HOLD, LAP, RAMP, SIZE, figure_eight, without_feedforward
from control.pid import CascadedPID, Reference, State
from sim.path_benchmark import SEEDS, score_all, tracking_error
from sim.run import CASES, simulate
from sim.wind import Wind, drag_force

STILL_AIR = Wind(mean=(0, 0, 0), gust=(0, 0, 0))


def test_path_derivatives_match_finite_differences():
    dt = 1e-4
    t = np.arange(HOLD - 0.5, HOLD + RAMP + LAP, dt)
    refs = [figure_eight(x) for x in t]
    pos, vel, accel = (np.array([getattr(r, k) for r in refs]) for k in ("pos", "vel", "accel"))
    assert np.allclose((pos[2:] - pos[:-2]) / (2 * dt), vel[1:-1], atol=1e-4)
    assert np.allclose((vel[2:] - vel[:-2]) / (2 * dt), accel[1:-1], atol=1e-3)
    assert np.abs(np.diff(accel, axis=0)).max() < 0.01  # no jump in acceleration


def test_path_starts_at_rest_and_is_flyable():
    first = figure_eight(0)
    assert np.allclose(first.pos, CENTRE) and not first.vel.any() and not first.accel.any()
    refs = [figure_eight(t) for t in np.arange(0, HOLD + RAMP + LAP, 0.01)]
    assert np.allclose(np.max([r.pos for r in refs], axis=0), CENTRE + SIZE, atol=1e-3)
    assert np.abs([r.vel for r in refs]).max() < 0.9  # m/s per axis, the PID limit is 1.0


def test_wind_repeats_and_has_the_stated_statistics():
    wind = Wind()
    assert np.array_equal(wind.series(500, 0.002, 3), wind.series(500, 0.002, 3))
    assert not np.array_equal(wind.series(500, 0.002, 3), wind.series(500, 0.002, 4))
    v = wind.series(40_000, 0.05, 0)  # 2000 s
    assert np.allclose(v.mean(0), wind.mean, atol=0.06)
    assert np.allclose(v.std(0), wind.gust, rtol=0.06)
    lag = round(wind.gust_time / 0.05)
    x = v - v.mean(0)
    assert np.allclose((x[lag:] * x[:-lag]).mean(0) / x.var(0), np.exp(-1), atol=0.06)


def test_drag_pushes_with_the_wind_and_against_motion():
    level, still = np.eye(3), np.zeros(3)
    assert np.allclose(drag_force(P, level, still, np.array([1.0, 0, 0])), [P.drag[0], 0, 0])
    assert np.allclose(drag_force(P, level, np.array([0, 0, 1.0]), still), [0, 0, -P.drag[2]])
    # Nose down by 90 degrees: body z lies along world x, so the z coefficient applies there.
    nose_down = np.array([[0, 0, 1.0], [0, 1, 0], [-1, 0, 0]])
    assert np.allclose(drag_force(P, nose_down, still, np.array([1.0, 0, 0])), [P.drag[2], 0, 0])


def test_every_controller_sees_the_same_wind():
    a = simulate(CascadedPID(), figure_eight, 1, start=CENTRE, wind=Wind(), seed=2)
    b = simulate(CascadedPID(), without_feedforward(figure_eight), 1, start=CENTRE, wind=Wind(), seed=2)
    assert np.array_equal(a["wind"], b["wind"]) and a["wind"].any()


def test_feedforward_is_exact_when_there_is_no_error():
    c = CascadedPID()
    ref = Reference(CENTRE, vel=np.array([0.5, -0.4, 0.1]), accel=np.array([0.6, -0.5, 0.3]))
    s = simulate(c, lambda t: ref, 0.002, start=CENTRE)  # gives a level state to copy
    c.reset()
    c.update(State(ref.pos, ref.vel, s["quat"][0], np.zeros(3)), ref)
    assert np.allclose(c.accel_ref, ref.accel)


def test_feedforward_removes_most_of_the_lag():
    with_ff = tracking_error(simulate(CascadedPID(), figure_eight, HOLD + RAMP + LAP, start=CENTRE, wind=STILL_AIR))
    without = tracking_error(simulate(CascadedPID(), without_feedforward(figure_eight), HOLD + RAMP + LAP,
                                      start=CENTRE, wind=STILL_AIR))
    assert with_ff.rms < 0.2 * without.rms


@pytest.fixture(scope="module")
def scores():
    return score_all(names=("PID", "LQR"))


@pytest.mark.parametrize("name", ["PID", "LQR"])
@pytest.mark.parametrize("case", CASES)
def test_follows_the_path_in_wind(name, case, scores):
    """Noise, delay, uneven motors and wind. Worst of all seeds."""
    for seed in SEEDS:
        e = scores[name, case, seed]
        assert e.rms < 0.10 and e.worst < 0.25, f"seed {seed}: {e}"
