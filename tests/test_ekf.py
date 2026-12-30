"""The EKF: signs, Jacobians, what it can and cannot observe, then accuracy on recorded flights."""
import copy

import numpy as np
import pytest

from control.ekf import ACCEL_BIAS, ANGLE, EKF, GYRO_BIAS, N, P, UP, V, matrix, rotate, skew
from control.measurement import Measurement
from control.params import GRAVITY
from control.params import OWN_SENSORS as SENSORS
from control.pid import DT, RATE_HZ, State
from sim.estimator_benchmark import HONESTY_LIMITS, LIMITS, SEEDS, listen, run_all, turn_between
from sim.sensor_demo import dead_reckon, record
from sim.sensors import IDEAL, Sensors

LEVEL = np.array([1.0, 0, 0, 0])
REST = Measurement(np.zeros(3), GRAVITY * UP)


def hovering(quat=LEVEL, vel=(0, 0, 0), height=1.0) -> EKF:
    ekf = EKF()
    ekf.start(State(np.array([0, 0, height]), np.array(vel, float), np.array(quat, float), np.zeros(3)))
    return ekf


def moving(tilt=0.3) -> EKF:
    """A state with every term of the models switched on. The tilt is outside the cone of the range sensor."""
    ekf = hovering(rotate(rotate(LEVEL, np.array([0, 0, 0.7])), np.array([tilt, -0.8 * tilt, 0])), (0.8, -0.5, 0.3), 1.2)
    ekf.gyro_bias, ekf.accel_bias = np.array([0.01, -0.02, 0.03]), np.array([0.2, -0.1, 0.3])
    ekf.gyros[:] = [0.5, -0.4, 0.3]
    return ekf


def difference(a: EKF, b: EKF) -> np.ndarray:
    """Error state that takes a to b."""
    return np.concatenate([b.pos - a.pos, b.vel - a.vel, turn_between(a.quat, b.quat),
                           b.gyro_bias - a.gyro_bias, b.accel_bias - a.accel_bias])


def numerical(ekf: EKF, function, eps=1e-5) -> np.ndarray:
    """Slope of `function(ekf)` for each error state, by central differences."""
    columns = []
    for e in eps * np.eye(N):
        low, high = copy.copy(ekf), copy.copy(ekf)
        low.apply(-e)
        high.apply(e)
        columns.append((function(high) - function(low)) / (2 * eps))
    return np.array(columns).T


# Signs

def test_high_range_reading_raises_the_height_only():
    ekf = hovering()
    ekf.update(Measurement(REST.gyro, REST.accel, range=1.01))
    assert 1.0 < ekf.pos[2] < 1.01
    assert np.allclose(ekf.pos[:2], 0) and np.allclose(ekf.vel[:2], 0)


@pytest.mark.parametrize("axis", [0, 1])
def test_flow_raises_the_speed_along_its_own_axis(axis):
    ekf = hovering()
    flow = np.zeros(2)
    flow[axis] = 5
    ekf.update(Measurement(REST.gyro, REST.accel, flow=flow))
    assert ekf.vel[axis] > 1e-5
    assert np.allclose(np.delete(ekf.vel, axis), 0)


def test_flow_from_pure_rotation_is_not_mistaken_for_speed():
    ekf = hovering()
    rate = np.array([0.6, -0.5, 0])
    counts = SENSORS.flow_counts_per_rad / SENSORS.flow_hz * np.array([-rate[1], rate[0]])
    ekf.update(Measurement(rate, REST.accel, flow=counts))
    assert np.allclose(ekf.vel, 0)


def test_level_drone_at_rest_stays_put():
    ekf = hovering()
    for _ in range(RATE_HZ):
        s = ekf.update(REST)
    assert np.allclose(s.pos, UP) and np.allclose(s.vel, 0) and np.allclose(s.quat, LEVEL)


# Jacobians

@pytest.mark.parametrize("tilt", [0.0, 0.05, 0.3])
def test_predict_jacobian(tilt):
    ekf = moving(tilt)
    gyro, accel = np.array([1.0, -2.0, 0.5]), np.array([0.5, -0.8, 11.0])
    after = copy.copy(ekf)
    after.predict(gyro, accel)

    def moved(x):
        x.predict(gyro, accel)
        return difference(after, x)
    slope = ekf.transition(gyro - ekf.gyro_bias, accel - ekf.accel_bias)
    # Turning while the bias acts is left out of the model. It is a factor of rate * DT / 2, about 0.2 percent.
    assert np.allclose(slope, numerical(ekf, moved), atol=1e-5)


@pytest.mark.parametrize("tilt", [0.01, 0.3])  # inside and outside the cone
def test_range_jacobian(tilt):
    ekf = moving(tilt)
    assert np.allclose(ekf.range_model()[1], numerical(ekf, lambda x: x.range_model()[0]), atol=1e-6)


@pytest.mark.parametrize("axis", [0, 1])
@pytest.mark.parametrize("tilt", [0.0, 0.3])
def test_flow_jacobian(axis, tilt):
    ekf = moving(tilt)
    assert np.allclose(ekf.flow_model(axis)[1], numerical(ekf, lambda x: x.flow_model(axis)[0]), atol=1e-6)


@pytest.mark.parametrize("tilt", [0.0, 0.05, 0.3])
def test_filter_and_simulated_sensors_agree(tilt):
    """Two separate pieces of code for the same physics. The simulator must not use the filter's model."""
    ekf = moving(tilt)
    ekf.gyro_bias = np.zeros(3)
    sensors = Sensors(IDEAL)
    seen = [sensors.measure(ekf.pos[2], ekf.rot, ekf.vel, ekf.gyros[0], np.zeros(3)) for _ in range(20)]
    distance = next(m.range for m in seen if m.range is not None)
    flow = next(m.flow for m in seen if m.flow is not None)
    assert distance == pytest.approx(ekf.range_model()[0], abs=0.6e-3)
    assert np.allclose(flow, [ekf.flow_model(0)[0], ekf.flow_model(1)[0]], atol=0.51)


# What the readings can and cannot tell

def readings_slope(ekf):
    return np.array([ekf.range_model()[1], ekf.flow_model(0)[1], ekf.flow_model(1)[1]])


def test_position_and_heading_change_no_reading():
    """Shift the whole flight sideways, or turn it about the vertical: every reading stays the same."""
    ekf = moving()
    gyro, accel = np.array([1.0, -2.0, 0.5]), np.array([0.5, -0.8, 11.0])
    f = ekf.transition(gyro - ekf.gyro_bias, accel - ekf.accel_bias)

    def hidden(x):
        shift_x, shift_y, turn = np.zeros((3, N))
        shift_x[0] = shift_y[1] = 1
        turn[P], turn[V], turn[ANGLE] = np.cross(UP, x.pos), np.cross(UP, x.vel), x.rot.T @ UP
        return np.array([shift_x, shift_y, turn]).T
    before = hidden(ekf)
    assert np.allclose(readings_slope(ekf) @ before, 0, atol=1e-9)
    ekf.predict(gyro, accel)
    assert np.allclose(f @ before, hidden(ekf), atol=1e-6)  # still hidden one step later


def test_what_steady_hover_hides():
    ekf = hovering()
    f = ekf.transition(np.zeros(3), GRAVITY * UP)
    f = np.linalg.matrix_power(f, 50)  # 0.1 s apart, so the test is well scaled
    rows, slope = [], readings_slope(ekf)
    for _ in range(N):
        rows.append(slope)
        slope = slope @ f
    seen = np.vstack(rows) / np.abs(np.vstack(rows)).max(0).clip(1e-9)
    assert np.linalg.matrix_rank(seen, tol=1e-6) == 9

    # Hidden: x, y, yaw, yaw gyro bias, and one mix of tilt and accelerometer bias per axis.
    tilt = np.zeros((2, N))
    for i, axis in enumerate((0, 1)):
        tilt[i, ANGLE] = np.eye(3)[axis]
        tilt[i, ACCEL_BIAS] = -skew(GRAVITY * UP) @ np.eye(3)[axis]  # cancels the false acceleration
    states = np.eye(N)
    hidden = np.vstack([states[0], states[1], states[ANGLE][2], states[GYRO_BIAS][2], tilt])
    assert np.allclose(np.vstack(rows) @ hidden.T, 0, atol=1e-9)
    assert np.linalg.matrix_rank(hidden) == N - 9


# Robustness

def test_outlier_is_thrown_away():
    ekf = hovering()
    ekf.update(Measurement(REST.gyro, REST.accel, range=3.0, flow=np.array([10 * SENSORS.flow_noise, 0])))
    assert ekf.rejected == 2
    assert np.allclose(ekf.pos, UP) and np.allclose(ekf.vel, 0)


# Recorded flights

@pytest.fixture(scope="module")
def ideal_flight():
    return record(IDEAL, seconds=14)


def test_imu_alone_matches_dead_reckoning(ideal_flight):
    """Two separate pieces of code for the predict step."""
    log, m = ideal_flight
    ekf = EKF()
    ekf.start(State(log["pos"][0], log["vel"][0], log["quat"][0], log["omega"][0]))
    pos = [ekf.update(Measurement(x.gyro, x.accel)).pos for x in m]
    assert np.linalg.norm(pos - dead_reckon(log, m), axis=1).max() < 0.02
    assert np.linalg.norm(pos - log["pos"], axis=1).max() < 0.02


def test_ideal_sensors_reproduce_the_flight(ideal_flight):
    """Only the start is wrong here. The filter still expects noisy sensors."""
    log, m = ideal_flight
    result = listen(log, m, Sensors(IDEAL))
    last = result.error[-5 * RATE_HZ:]
    assert np.abs(last[:, 2]).max() < 0.005  # m
    assert np.abs(last[:, 3:6]).max() < 0.05  # m/s
    assert np.abs(last[:, 6:8]).max() < np.radians(1)


@pytest.fixture(scope="module")
def flights():
    return {seed: result for (_, seed), (result, *_) in run_all().items()}


@pytest.mark.parametrize("quantity", LIMITS)
def test_accuracy_on_the_windy_path(quantity, flights):
    worst = max(flights[s].rms()[quantity] for s in SEEDS)
    assert worst < LIMITS[quantity]


def test_filter_is_honest_about_its_uncertainty(flights):
    honesty = np.mean([f.honesty.mean() for f in flights.values()])
    assert HONESTY_LIMITS[0] < honesty < HONESTY_LIMITS[1]


def test_no_good_reading_is_thrown_away(flights):
    assert sum(f.rejected for f in flights.values()) == 0


def test_covariance_stays_valid(ideal_flight):
    log, m = ideal_flight
    ekf = EKF()
    ekf.start(State(log["pos"][0], log["vel"][0], log["quat"][0], log["omega"][0]))
    for x in m:
        ekf.update(x)
    assert np.array_equal(ekf.cov, ekf.cov.T)
    assert np.linalg.eigvalsh(ekf.cov).min() > 0


def test_rotation_helpers():
    q = rotate(rotate(LEVEL, np.array([0.1, 0.2, 0.3])), np.array([-0.2, 0.1, 0.05]))
    assert np.allclose(matrix(q) @ matrix(q).T, np.eye(3))
    # Quarter turn about z: body x points along world y.
    assert np.allclose(matrix(rotate(LEVEL, np.array([0, 0, np.pi / 2]))) @ [1, 0, 0], [0, 1, 0])
    small = np.array([1e-3, -2e-3, 1.5e-3])
    assert np.allclose(turn_between(q, rotate(q, small)), small, atol=1e-8)
    assert DT * RATE_HZ == 1
