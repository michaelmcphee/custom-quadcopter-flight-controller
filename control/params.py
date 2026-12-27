"""Physical constants of the drone. The only place they are defined.

SI units. World and body frames: x forward, y left, z up.
Reference drone: Bitcraze Crazyflie 2.1+ with its standard propellers.

Sources
[FW]   github.com/bitcraze/crazyflie-firmware, commit 570b31b, src/platform/interface/platform_defaults_cf2.h
[LEE]  same commit, src/modules/src/controller/controller_lee.c, which cites J. Foerster,
       "System Identification of the Crazyflie 2.0 Nano Quadrocopter", ETH Zurich
[MIX]  same commit, src/modules/src/power_distribution_quadrotor.c
[ESC]  Eschmann, Albani, Loianno, "Data-Driven System Identification of Quadrotors Subject to
       Motor Delays", arXiv 2404.07837v2, section IV
[GYM]  github.com/utiasDSL/gym-pybullet-drones, commit 5e0d73a, assets/cf2x.urdf and _drag in
       envs/BaseAviary.py, which credits J. Foerster's identification of the Crazyflie 2.0
"""
from dataclasses import dataclass
from math import sqrt

GRAVITY = 9.81  # m/s^2


@dataclass(frozen=True)
class QuadParams:
    mass: float = 0.029  # kg [FW] CF_MASS, also the product page takeoff weight
    # kg m^2 [LEE]. ESTIMATE for the 2.1+: measured on the 27 g Crazyflie 2.0.
    # The MuJoCo Menagerie model uses values about 45 percent higher in roll and pitch.
    inertia: tuple[float, float, float] = (16.571710e-6, 16.655602e-6, 29.261652e-6)
    arm: float = 0.046  # m, centre to rotor along the diagonal [FW] ARM_LENGTH
    thrust_max: float = 0.12  # N per motor [FW] THRUST_MAX, 2.1+ propellers
    # Real motors stop below about 0.013 N ([FW] THRUST_MIN). The simulator allows 0.
    torque_per_thrust: float = 0.0069928948992470565  # m [FW] THRUST2TORQUE, 2.1+ propellers
    motor_tau: float = 0.072  # s, first-order thrust lag [ESC], identified on a Crazyflie
    # N per m/s of air speed, body x, y, z. ESTIMATE for the 2.1+: [GYM] is for 2.0 propellers.
    # [GYM] gives 9.1785e-7 (x, y) and 10.311e-7 (z) times the sum of rotor speeds in rad/s.
    # That sum is 6284 rad/s at hover for 29 g, from its 3.16e-10 N/rpm^2. We hold it constant.
    drag: tuple[float, float, float] = (0.00577, 0.00577, 0.00648)

    @property
    def hover_thrust(self) -> float:
        """Thrust per motor that balances the weight, N."""
        return self.mass * GRAVITY / 4

    @property
    def rotor_xy(self) -> tuple[tuple[float, float], ...]:
        """Rotor positions [MIX]: M1 front right, M2 back right, M3 back left, M4 front left."""
        d = self.arm / sqrt(2)
        return ((d, -d), (-d, -d), (-d, d), (d, d))

    @property
    def yaw_sign(self) -> tuple[int, int, int, int]:
        """Sign of the reaction torque about +z from each motor [MIX]."""
        return (-1, 1, -1, 1)


CRAZYFLIE = QuadParams()
