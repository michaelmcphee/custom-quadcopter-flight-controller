"""Sensor models: signs, sizes, rates and noise, then a check that they agree with the simulated motion."""
import mujoco
import numpy as np
import pytest

from control.params import GRAVITY, OWN_DRONE
from control.params import OWN_SENSORS as SENSORS
from control.pid import RATE_HZ
from sim.plant import REST_HEIGHT, build_model
from sim.sensor_demo import dead_reckon, record
from sim.sensors import IDEAL, Sensors

LEVEL, ZERO = np.eye(3), np.zeros(3)


def tilted(axis, angle):
    quat, rot = np.zeros(4), np.zeros(9)
    mujoco.mju_axisAngle2Quat(quat, np.eye(3)[axis], angle)
    mujoco.mju_quat2Mat(rot, quat)
    return rot.reshape(3, 3)


def readings(params, seconds, *state, seed=0):
    sensors = Sensors(params, seed)
    return [sensors.measure(*state) for _ in range(round(seconds * RATE_HZ))]


def flow_rate(height, rot, vel, omega):
    """Mean flow in rad/s."""
    flow = [m.flow for m in readings(IDEAL, 1, height, rot, np.array(vel, float), np.array(omega, float), ZERO)
            if m.flow is not None]
    return np.mean(flow, axis=0) * IDEAL.flow_hz / IDEAL.flow_counts_per_rad


def test_accelerometer_on_the_floor_and_in_free_fall():
    data = mujoco.MjData(model := build_model())
    data.qpos[2] = REST_HEIGHT
    while data.time < 1:
        mujoco.mj_step(model, data)
    mujoco.mj_forward(model, data)
    assert np.allclose(Sensors(IDEAL).read(data).accel, [0, 0, GRAVITY], atol=0.02)
    data.qpos[2], data.qvel[:] = 1, 0
    mujoco.mj_forward(model, data)
    assert np.allclose(Sensors(IDEAL).read(data).accel, 0, atol=1e-6)


def test_accelerometer_signs_when_held_at_a_tilt():
    # Nose down (+pitch): body x points partly down, so the support force has a part along -x.
    assert readings(IDEAL, 0.01, 1, tilted(1, 0.1), ZERO, ZERO, ZERO)[0].accel[0] == pytest.approx(-GRAVITY * np.sin(0.1))
    # Left side up (+roll): the support force has a part along +y.
    assert readings(IDEAL, 0.01, 1, tilted(0, 0.1), ZERO, ZERO, ZERO)[0].accel[1] == pytest.approx(GRAVITY * np.sin(0.1))


def test_accelerometer_does_not_see_tilt_in_flight():
    """Thrust is along body z, so a drone that accelerates sideways reads no sideways force."""
    data = mujoco.MjData(model := build_model())
    data.qpos[2] = 1
    mujoco.mju_axisAngle2Quat(data.qpos[3:7], [0.0, 1, 0], 0.2)
    data.act[:] = OWN_DRONE.hover_thrust
    mujoco.mj_forward(model, data)
    assert data.qacc[0] > 1  # m/s^2, it does accelerate forward
    assert np.allclose(Sensors(IDEAL).read(data).accel, [0, 0, GRAVITY], atol=0.01)


def test_flow_signs_and_sizes():
    # At 2 m height, 1 m/s moves the ground by 0.5 rad/s. One count is 0.01 rad/s, hence the tolerance.
    assert np.allclose(flow_rate(2, LEVEL, [1, 0, 0], ZERO), [0.5, 0], atol=0.006)
    assert np.allclose(flow_rate(2, LEVEL, [0, 1, 0], ZERO), [0, 0.5], atol=0.006)
    assert np.allclose(flow_rate(1, LEVEL, ZERO, [2, 0, 0]), [0, 2], atol=0.006)
    assert np.allclose(flow_rate(1, LEVEL, ZERO, [0, 2, 0]), [-2, 0], atol=0.006)
    assert np.allclose(flow_rate(1, LEVEL, ZERO, [0, 0, 2]), [0, 0], atol=0.006)


def test_flow_matches_a_camera_looking_at_a_fixed_floor_point():
    """Independent check: project the point under the camera, move the drone a little, project it again."""
    rot, omega, vel, height, dt = tilted(1, 0.3) @ tilted(0, 0.2), np.array([1.0, -2, 0.5]), np.array([0.8, 0.4, 0.3]), 1.2, 1e-5
    camera = np.array([0, 0, height])
    point = camera - rot[:, 2] * height / rot[2, 2]
    turn, quat = np.zeros(9), np.array([1.0, 0, 0, 0])
    mujoco.mju_quatIntegrate(quat, omega, dt)
    mujoco.mju_quat2Mat(turn, quat)
    seen = (rot @ turn.reshape(3, 3)).T @ (point - camera - vel * dt)
    shift = seen[:2] / -seen[2]  # tangent of the angle, forward and left
    assert np.allclose(flow_rate(height, rot, vel, omega), -shift / dt, atol=0.006)


def test_range_at_tilt():
    def distance(angle):
        return next(m.range for m in readings(IDEAL, 0.1, 1, tilted(0, angle), ZERO, ZERO, ZERO) if m.range)
    cone = SENSORS.range_half_cone
    assert distance(0) == distance(0.9 * cone) == 1
    assert distance(cone + np.radians(20)) == pytest.approx(1 / np.cos(np.radians(20)), abs=1e-3)


def test_rates():
    m = readings(SENSORS, 10, 1, LEVEL, ZERO, ZERO, ZERO)
    assert sum(x.range is not None for x in m) == 10 * SENSORS.range_hz
    assert sum(x.flow is not None for x in m) == 10 * SENSORS.flow_hz


@pytest.mark.parametrize("height, range_works, flow_works", [(0.016, 0, 0), (0.06, 1, 0), (0.5, 1, 1), (7, 0, 1)])
def test_no_reading_outside_the_working_height(height, range_works, flow_works):
    m = readings(SENSORS, 1, height, LEVEL, ZERO, ZERO, ZERO)
    assert any(x.range is not None for x in m) == range_works
    assert any(x.flow is not None for x in m) == flow_works


def test_noise_has_the_stated_size():
    m = readings(SENSORS, 40, 1, LEVEL, ZERO, ZERO, ZERO)
    flow = np.array([x.flow for x in m if x.flow is not None])
    ranges = np.array([x.range for x in m if x.range is not None])
    assert np.allclose(np.std([x.gyro for x in m], axis=0), SENSORS.gyro_noise, rtol=0.05)
    assert np.allclose(np.std([x.accel for x in m], axis=0), SENSORS.accel_noise, rtol=0.05)
    assert np.allclose(flow.std(0), np.hypot(SENSORS.flow_noise, 1 / np.sqrt(12)), rtol=0.06)  # plus rounding
    assert ranges.std() == pytest.approx(SENSORS.range_noise, rel=0.1)
    assert ranges.mean() == pytest.approx(1, abs=5e-4)


def test_bias_varies_between_seeds_with_the_stated_size():
    drones = [Sensors(seed=s) for s in range(1000)]
    assert np.allclose(np.std([d.gyro_bias for d in drones], axis=0), SENSORS.gyro_bias, rtol=0.1)
    assert np.allclose(np.std([d.accel_bias for d in drones], axis=0), SENSORS.accel_bias, rtol=0.1)


def test_noise_repeats_and_does_not_depend_on_the_flight():
    state = (LEVEL, ZERO, ZERO, ZERO)
    low, high = readings(SENSORS, 0.1, 0.01, *state, seed=4), readings(SENSORS, 0.1, 1, *state, seed=4)
    other = readings(SENSORS, 0.1, 1, *state, seed=5)
    assert all(np.array_equal(a.gyro, b.gyro) and np.array_equal(a.accel, b.accel) for a, b in zip(low, high))
    assert not np.array_equal(high[0].gyro, other[0].gyro)


@pytest.fixture(scope="module")
def ideal_flight():
    return record(IDEAL, seconds=14)


def test_ideal_imu_reproduces_the_flight(ideal_flight):
    """Integrating perfect gyro and accelerometer readings must give back the path. Ties signs, frames and units."""
    log, m = ideal_flight
    assert np.ptp(log["pos"][:, 0]) > 1.9  # m, the flight really went somewhere
    assert np.linalg.norm(dead_reckon(log, m) - log["pos"], axis=1).max() < 0.01


def test_ideal_flow_and_range_agree_with_the_true_motion(ideal_flight):
    log, m = ideal_flight
    speed, height = [], []
    for k, x in enumerate(m):
        if x.range is not None:
            up = 1 - 2 * np.sum(log["quat"][k, 1:3] ** 2)  # cosine of the tilt
            height.append(x.range * np.cos(max(np.arccos(up) - IDEAL.range_half_cone, 0)) - log["pos"][k, 2])
        if x.flow is not None:
            rate = x.flow * IDEAL.flow_hz / IDEAL.flow_counts_per_rad
            gyro = np.mean([y.gyro for y in m[k + 1 - RATE_HZ // IDEAL.flow_hz:k + 1]], axis=0)
            guess = log["pos"][k, 2] * np.array([rate[0] + gyro[1], rate[1] - gyro[0]])
            speed.append(guess - log["vel"][k, :2])  # tilt is ignored, it stays under about 12 degrees
    assert np.sqrt(np.mean(np.square(speed))) < 0.1  # m/s
    assert np.abs(height).max() < 0.002
