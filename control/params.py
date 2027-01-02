"""Physical constants of the drones. The only place they are defined.

SI units. World and body frames: x forward, y left, z up.
OWN_DRONE and OWN_SENSORS are the drone we build, see docs/DESIGN.md. They are the default everywhere.
    Most values are an ESTIMATE until milestone 4 measures them.
CRAZYFLIE and CRAZYFLIE_SENSORS are a Bitcraze Crazyflie 2.1+ with a Flow deck v2. Its numbers are published,
    so it is the source of several estimates, and a second drone to test the controllers on.

Sources
[FW]   github.com/bitcraze/crazyflie-firmware, commit 570b31b, src/platform/interface/platform_defaults_cf2.h
[LEE]  same commit, src/modules/src/controller/controller_lee.c, which cites J. Foerster,
       "System Identification of the Crazyflie 2.0 Nano Quadrocopter", ETH Zurich
[MIX]  same commit, src/modules/src/power_distribution_quadrotor.c
[ESC]  Eschmann, Albani, Loianno, "Data-Driven System Identification of Quadrotors Subject to
       Motor Delays", arXiv 2404.07837v2, section IV
[GYM]  github.com/utiasDSL/gym-pybullet-drones, commit 5e0d73a, assets/cf2x.urdf and _drag in
       envs/BaseAviary.py, which credits J. Foerster's identification of the Crazyflie 2.0
[IMU]  Bosch BMI088, the IMU on the Crazyflie 2.1+. Product page, and product flyer BST-BMI088-FL000
[FLOW] same firmware commit, src/modules/src/kalman_core/mm_flow.c and src/deck/drivers/src/flowdeck_v1v2.c
[TOF]  same firmware commit, src/modules/src/kalman_core/mm_tof.c and src/deck/drivers/src/zranger2.c
[NBM]  notblackmagic.com/projects/motor-test-stand, generic 8520 motor with a 75 mm Tello propeller
[MTF]  micoair.com/en/docs, pages "MTF-02/02P sensors" and "Micolink"
[MPU]  InvenSense MPU-6000 and MPU-6050 datasheet, PS-MPU-6000A-00 revision 3.4, section 6.2
"""
from dataclasses import dataclass
from math import radians, sqrt

GRAVITY = 9.81  # m/s^2


@dataclass(frozen=True)
class QuadParams:
    mass: float  # kg
    inertia: tuple[float, float, float]  # kg m^2, roll, pitch, yaw
    arm: float  # m, centre to rotor along the diagonal
    thrust_max: float  # N per motor
    torque_per_thrust: float  # m, reaction torque of a rotor for each N of thrust
    motor_tau: float  # s, first-order lag from commanded to real thrust
    drag: tuple[float, float, float]  # N per m/s of air speed, body x, y, z, all rotors together at hover

    @property
    def hover_thrust(self) -> float:
        """Thrust per motor that balances the weight, N."""
        return self.mass * GRAVITY / 4

    @property
    def rotor_xy(self) -> tuple[tuple[float, float], ...]:
        """Rotor positions: M1 front right, M2 back right, M3 back left, M4 front left. Same order as [MIX]."""
        d = self.arm / sqrt(2)
        return ((d, -d), (-d, -d), (-d, d), (d, d))

    @property
    def yaw_sign(self) -> tuple[int, int, int, int]:
        """Sign of the reaction torque about +z from each motor. M1 and M3 turn counterclockwise, as in [MIX]."""
        return (-1, 1, -1, 1)


CRAZYFLIE = QuadParams(
    mass=0.029,  # [FW] CF_MASS, also the product page takeoff weight
    # [LEE]. ESTIMATE for the 2.1+: measured on the 27 g Crazyflie 2.0.
    # The MuJoCo Menagerie model uses values about 45 percent higher in roll and pitch.
    inertia=(16.571710e-6, 16.655602e-6, 29.261652e-6),
    arm=0.046,  # [FW] ARM_LENGTH
    thrust_max=0.12,  # [FW] THRUST_MAX, 2.1+ propellers
    # Real motors stop below about 0.013 N ([FW] THRUST_MIN). The simulator allows 0.
    torque_per_thrust=0.0069928948992470565,  # [FW] THRUST2TORQUE, 2.1+ propellers
    motor_tau=0.072,  # [ESC], identified on a Crazyflie
    # ESTIMATE for the 2.1+: [GYM] is for 2.0 propellers.
    # [GYM] gives 9.1785e-7 (x, y) and 10.311e-7 (z) times the sum of rotor speeds in rad/s.
    # That sum is 6284 rad/s at hover for 29 g, from its 3.16e-10 N/rpm^2. We hold it constant.
    drag=(0.00577, 0.00577, 0.00648),
)

OWN_DRONE = QuadParams(
    mass=0.071,  # ESTIMATE: sum of the parts in sim/parts.py
    inertia=(61e-6, 60e-6, 111e-6),  # ESTIMATE: the same parts at their planned places
    arm=0.0566,  # our choice: motors on an 80 mm square
    thrust_max=0.29,  # [NBM] 30 g at 3.5 V, a battery that is nearly empty. 38.5 g at 4.2 V.
    torque_per_thrust=0.0112,  # ESTIMATE: Crazyflie value scaled by propeller diameter, 75 / 47 mm
    motor_tau=0.072,  # ESTIMATE: the Crazyflie value. A bigger motor and propeller may well be slower.
    # ESTIMATE: Crazyflie values times 2.4. For propellers of the same shape, drag grows with diameter^3 * speed,
    # and thrust with diameter^4 * speed^2. That gives (75/47)^3 = 4.1 and 0.6 times the hover speed.
    drag=(0.0140, 0.0140, 0.0157),
)


@dataclass(frozen=True)
class SensorParams:
    """An IMU, and a range and a flow sensor that look down.

    Noise values are standard deviations per sample. Biases are the spread from one flight to the next.
    """
    gyro_noise: float  # rad/s
    gyro_bias: float  # rad/s
    accel_noise: float  # m/s^2
    accel_bias: float  # m/s^2

    range_hz: int
    range_noise: float  # m
    range_step: float  # m, readings are whole multiples of this
    range_min: float  # m
    range_max: float  # m
    range_half_cone: float  # rad, the sensor sees the nearest point in this cone

    flow_hz: int
    flow_counts_per_rad: float  # counts for each radian that the ground moves across the view
    flow_noise: float  # counts
    flow_max: float  # counts, larger readings are thrown away
    flow_min_height: float  # m


CRAZYFLIE_SENSORS = SensorParams(
    # ESTIMATE, mostly motor vibration. The chip alone gives about 0.002:
    # 0.014 deg/s/sqrt(Hz) [IMU] through the firmware's 80 Hz filter.
    gyro_noise=0.05,
    # ESTIMATE of what is left after the firmware averages the gyro at rest before takeoff.
    # Without that step it would be up to 1 deg/s [IMU].
    gyro_bias=radians(0.2),
    # ESTIMATE, mostly motor vibration, set equal to the firmware's acceleration process noise.
    # The chip alone gives about 0.012: 230 ug/sqrt(Hz) [IMU] through the firmware's 30 Hz filter.
    accel_noise=0.5,
    accel_bias=0.020 * GRAVITY,  # 20 mg zero offset [IMU], read as one standard deviation

    range_hz=40,  # [TOF] one reading per 25 ms
    range_noise=0.0025,  # [TOF] expStdA. Holds below about 2 m, it grows fast above 2.5 m.
    range_step=0.001,  # [TOF] the driver returns whole millimetres
    range_min=0.04,  # ESTIMATE: shortest distance usually quoted for the VL53L1X
    range_max=5.0,  # [TOF] RANGE_OUTLIER_LIMIT
    range_half_cone=radians(7.5),  # [TOF] wide enough that small tilt has no effect

    flow_hz=100,  # [FLOW] one reading per 10 ms
    flow_counts_per_rad=35.0 / 0.71674 / 0.1,  # [FLOW]: 35 pixels / 0.71674 rad, 0.1 pixel per count
    flow_noise=2.0,  # [FLOW] flowStdFixed
    flow_max=100.0,  # [FLOW] OULIER_LIMIT
    flow_min_height=0.08,  # ESTIMATE: shortest distance usually quoted for the PMW3901
)

OWN_SENSORS = SensorParams(  # MPU-6000 and MicoAir MTF-02P
    gyro_noise=0.05,  # ESTIMATE, mostly motor vibration, as on the Crazyflie
    gyro_bias=radians(0.2),  # ESTIMATE: what is left after averaging the gyro at rest before takeoff
    accel_noise=0.5,  # ESTIMATE, mostly motor vibration, as on the Crazyflie
    # ESTIMATE: what is left after calibrating it on six sides, about 1 degree of false tilt.
    # Without calibration the MPU-6000 may be off by 50 mg in x and y and 80 mg in z [MPU].
    accel_bias=0.020 * GRAVITY,

    range_hz=50,  # [MTF]
    range_noise=0.005,  # ESTIMATE. [MTF] gives an accuracy of 2 cm below 2 m, but no noise.
    range_step=0.001,  # [MTF] whole millimetres
    range_min=0.02,  # [MTF]
    range_max=6.0,  # [MTF]
    range_half_cone=radians(1.0),  # [MTF] 2 degree field of view, so tilt does lengthen the reading

    flow_hz=50,  # [MTF]
    # [MTF] sends whole cm/s at 1 m height, which is 0.01 rad/s. One reading covers 1/50 s.
    flow_counts_per_rad=100.0 * 50,
    # ESTIMATE: gives the same position wander as the Flow deck, 4 cm per sqrt(s) at 1 m. Not in [MTF].
    flow_noise=29.0,
    flow_max=700.0,  # [MTF] 7 m/s at 1 m
    flow_min_height=0.08,  # [MTF]
)
