"""The design of our own drone: do the numbers agree, and does it fit? Flights are in test_flight.py."""
import numpy as np
import pytest

from control.params import GRAVITY, OWN_DRONE, OWN_SENSORS
from control.pid import RATE_HZ
from sim.design_check import THRUST, VOLTS, full_throttle, propeller_gap
from sim.parts import CAMERA_TOP, CORNERS, PARTS, PROP, M, mass_properties


def test_parameters_match_the_parts_list():
    mass, middle, inertia = mass_properties()
    assert OWN_DRONE.mass == pytest.approx(mass, rel=0.02)
    assert np.allclose(OWN_DRONE.inertia, inertia, rtol=0.05)
    assert np.allclose(1000 * np.array(OWN_DRONE.rotor_xy), CORNERS, atol=0.1)
    assert np.abs(middle[:2]).max() < 0.002  # m. Further off, two motors would work clearly harder.
    assert OWN_DRONE.thrust_max == pytest.approx(np.interp(3.5, VOLTS, THRUST) / 1000 * GRAVITY, rel=0.02)


def test_imu_sits_at_the_centre_of_mass():
    """Further away, rotation shows up as false acceleration, and the EKF does not correct for that."""
    _, middle, _ = mass_properties()
    assert np.linalg.norm(np.array(PARTS["IMU"][1]) - 1000 * middle) < 5  # mm


def test_inertia_of_one_solid_box():
    _, _, inertia = mass_properties({"box": (12.0, (5, 6, 7), (10, 20, 30), "")})
    assert np.allclose(inertia, 1e-9 * np.array([20**2 + 30**2, 10**2 + 30**2, 10**2 + 20**2]))


def test_propellers_hit_nothing():
    assert 2 * M - PROP >= 5  # mm between tips
    blade_bottom = min(PARTS[f"propeller {i}"][1][2] - 1 for i in range(1, 5))
    for name, (_, centre, size, _) in PARTS.items():
        if name.startswith("propeller"):
            continue
        top = CAMERA_TOP if name == "ESP32" else centre[2] + size[2] / 2
        assert top <= blade_bottom - 2 or propeller_gap(name) >= 5, name


def test_flies_with_a_nearly_empty_battery():
    """With the voltage lost on the way to the motors. test_flight.py shows that it flies at 1.25."""
    volts, thrust = full_throttle(3.5)
    assert 3.0 < volts < 3.3  # 0.2 to 0.5 V are lost on the way
    assert thrust / (1000 * mass_properties()[0]) > 1.4


def test_sensor_rates_fit_the_controller():
    assert RATE_HZ % OWN_SENSORS.flow_hz == 0  # the EKF averages the gyro over a whole number of steps
