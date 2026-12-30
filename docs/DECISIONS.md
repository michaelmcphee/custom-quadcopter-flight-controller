# Decisions

Newest first. Add an entry when a choice would be annoying to rediscover.

## 2026-12-29: Sensors for milestone 3
IMU, downward range sensor and optical flow, as on a Crazyflie 2.1+ with the Flow deck v2. This is the default purchase, so nothing in the estimator depends on hardware we would not have.
Nothing measures x, y or yaw directly. The EKF can hold velocity, height and tilt, but x, y and yaw will drift slowly. That is a limit of the sensors, not a bug. Removing it needs a position system (Lighthouse or motion capture).
Flow and range noise, rates and geometry come from the Bitcraze firmware. IMU noise is mostly vibration and is an ESTIMATE. The accelerometer offset is 20 mg from Bosch, about 1 degree of false tilt.
With the IMU alone, the position error is 8 to 29 m after 10 s over five seeds. That is the baseline.
One flow reading gives speed to about 0.4 m/s at 1 m height, so the filter must average many of them.

## 2026-12-27: LQR against PID on the windy path
The PID wins by about 0.2 cm RMS on every drone and seed: 1.6 against 1.8 cm on the nominal drone.
The PID first lost with mass +20%, 2.9 against 1.6 cm. That was a PID bug, not an LQR strength. Its tilt was divided by `g + vertical acceleration command`, which includes the height integral. With a wrong mass the integral is large, so the tilt was wrong by about the same 20 percent.
It now divides by plain `g`, as the LQR does, and scores 1.4 cm. The cost is a small tilt error during real vertical acceleration.
The LQR changes its motor commands about half as much from step to step (0.16 against 0.32 mN RMS).
About 1.1 cm of the error remains with no wind and no noise, for both. Neither controller gets the path's jerk, so the tilt lags. This is the likely cause, not tested.

## 2026-12-27: LQR design
One LQR per axis at 500 Hz with integral action, in `control/lqr.py`. Same speed and tilt limits as the PID.
Motor thrust is not measured, so the controller predicts it from its own commands. This removes the usual 60 degree margin guarantee of LQR. The first weights gave 35 degrees in tilt.
Correcting the prediction with the gyro was tried in the linear model. It helped only when fast enough to amplify gyro noise, so it was dropped. Penalising body rate harder (1 rad/s instead of 5) fixed it.
Weights were chosen on the linear model only, not on flights: phase margin above 50 degrees and delay margin above the PID's 18 ms.
Tilt loop, LQR against PID: phase margin 52 against 61 degrees, delay margin 24 against 18 ms, sensitivity peak 1.40 against 1.20.
Step and push flights passed without retuning. The weak spot is takeoff with the wrong mass: up to 0.83 cm RMS against a 1 cm limit, over 20 seeds.
The likely cause, not tested, is the slow height integral, with a pole at 0.5 rad/s where the PID has 2. Raising it is the first thing to try if mass error matters. It was left alone so the weights are not tuned to the test.

## 2026-12-27: Path test for comparing controllers
Figure eight, 2 m by 1 m, 8 s per lap, after a 4 s hover. Same noise and wind for every controller, fixed by the seed.
The PID now takes velocity and acceleration feedforward. Without it the error is 56 cm RMS, with it 1.6 cm. An LQR must beat the 1.6 cm, because beating a PID that lacks feedforward proves nothing.
Wind strength and gust time are estimates. Drag is linear in air speed, from gym-pybullet-drones, for Crazyflie 2.0 propellers.
Drag is small: 1 m/s of wind pushes with about 2 percent of the weight. The path uses about 10 degrees of tilt and 63 percent of motor thrust, so it does not test saturation.
Rotor drag is off unless `simulate` gets a `wind`, so the milestone 1 results still hold.

## 2026-12-27: PID loop speeds and setpoint weighting
The velocity integral ignores reference changes (setpoint weighting). A plain integral on position error settled in 6.4 s instead of 3.5 s.
Tilt poles are at 26 rad/s. At 18 rad/s the time responses looked fine, but the attitude and velocity loops interacted and the worst mode had a damping ratio of 0.31. It is now 0.71.
Cost: the delay margin fell from 32 ms to 18 ms. In simulation 16 ms of delay flies and 20 ms does not. Check the real loop delay before milestone 5.

## 2026-12-27: Inertia from the Bitcraze firmware
`control/params.py` uses the firmware values (Foerster, ETH Zurich), measured on the 27 g Crazyflie 2.0. The Menagerie model is about 45 percent higher in roll and pitch.
Neither is for the 29 g 2.1+, so tests also fly the higher value.

## 2026-12-27: Controls first, no custom PCB
The custom flight controller PCB is dropped. It is a common project, it delays all control work until the end, and the goal is controls and autonomy.
What is lost: board layout and hardware bring-up experience. Reopen only if a real need appears that no off-the-shelf board meets.

## 2026-12-27: Drone under 250 g
Transport Canada does not require registration or a pilot certificate under 250 g. Microdrone safety rules still apply.
Replaces the old 5-inch, 750 g target.

## 2026-12-27: Crazyflie as the reference drone
Chosen for simulation now and as the default purchase later. Reasons: about 29 g, safe indoors, open firmware in C, support for custom controllers, and existing simulators, including one from the manufacturer.
Limits: small payload, and stable position hold needs an extra positioning sensor such as the Flow deck.
Seen on 2026-12-27: Crazyflie 2.1+ at 240 USD, Crazyflie 2.1 Brushless at 480 USD and out of stock until mid January at Bitcraze. The radio and Flow deck cost extra. Not a commitment to buy.

## 2026-12-27: MuJoCo for simulation
Installs with pip on Windows, is fast, and has a Crazyflie model under the MIT License.
The model is from `google-deepmind/mujoco_menagerie`, commit 0b8773a. Its actuators are placeholders, see `CLAUDE.md`.

## 2026-12-27: Repo stays in OneDrive
Owner's choice. Protection: venv and large outputs stay outside sync or out of git, and work is committed and pushed every session so GitHub holds a good copy.
