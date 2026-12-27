# Autonomous drone: controls from scratch

I am writing, simulating and eventually flying my own controllers and estimators on a small quadrotor. The end goal is a drone that follows a moving target and finds it again after it is hidden.

![PID and LQR flying the same figure eight in gusty wind, side by side, with their tracking error below](docs/img/path.gif)

*Simulation, not a real flight. Both drones get the same wind and sensor noise. The yellow dot is the target, and the inset is centred on it.*

## Status

Milestones 1 and 2 of 6 are done, both in simulation. No hardware has been flown.

| # | Milestone | Status |
|---|---|---|
| 1 | Hover in simulation with a cascaded PID | Done |
| 2 | LQR against PID on the same path, noise and wind | Done |
| 3 | EKF, flying from noisy sensors instead of true state | Next |
| 4 | Controller and estimator ported to C | |
| 5 | Real flight, compared with simulation | |
| 6 | Follow a target and find it again after it is hidden | |

Details are in [docs/PLAN.md](docs/PLAN.md), and the reasons behind each choice are in [docs/DECISIONS.md](docs/DECISIONS.md).

## How it works

The simulated drone is based on the 29 g Bitcraze Crazyflie 2.1+. It runs in MuJoCo with four separate motor thrusts, each with a limit and a 72 ms lag. Physical constants are in [control/params.py](control/params.py), each with its source.

### PID

Three nested loops:

| Loop | Rate | Type | Output |
|---|---|---|---|
| Position and velocity | 50 Hz | P, then PI | Tilt and total thrust |
| Attitude | 250 Hz | P | Body rates |
| Body rate | 500 Hz | PID | Torques |

A mixer turns thrust and torques into four motor commands. When a motor reaches its limit, it gives up yaw first, then thrust, and keeps roll and pitch for last.

Three things shaped the design:

- **Motor lag is the bottleneck.** With proportional gains alone, the lag forces every attitude pole to be slow. Derivative action on the body rate adds the damping that allows a faster loop.
- **The integral ignores target changes.** Weighting the setpoint means the integral only learns real disturbances. This cut the settling time for a 1 m step from 6.4 s to 3.5 s.
- **Time responses can hide a weak design.** An early version flew well, but a separate pole check found a mode with a damping ratio of 0.31. It is now 0.71, at the cost of delay margin, which fell from 32 ms to 18 ms.

### LQR

One LQR per axis at 500 Hz, with integral action. It picks all gains of an axis in one calculation, by trading tracking error against motor effort. It has the same speed and tilt limits as the PID.

Motor thrust is not measured, so the controller predicts it from its own commands. That removes the 60 degree phase margin that textbook LQR guarantees. The first weights left only 35 degrees. Penalising body rate harder brought it to 52.

## Results

### Figure eight in gusty wind

Both controllers know the path's velocity and acceleration. Each number covers five seeds of noise and wind, with 4 ms of delay and uneven motors.

| RMS error | PID | LQR |
|---|---|---|
| Nominal drone | **1.6 cm** | 1.8 cm |
| Mass +20% | **1.4 cm** | 1.6 cm |
| Mass -20% | **2.1 cm** | 2.3 cm |
| Motor lag +20% | **1.6 cm** | 1.8 cm |
| Inertia +45% | **1.7 cm** | 1.8 cm |

![Path from above and tracking error over time for each controller](docs/img/path.png)

- **LQR did not beat a well-tuned PID.** The PID is ahead by about 0.2 cm on every drone and every seed.
- **An early LQR win was a PID bug.** With 20% extra mass, the PID first scored 2.9 cm and lost. Its tilt formula wrongly included the height integral, so the heavy drone tilted too little. With that fixed, it scores 1.4 cm.
- **Feedforward matters far more than the choice of controller.** Without the path's velocity and acceleration, the same PID is off by 56 cm.
- **The LQR is gentler on the motors.** Its commands change about half as much from one step to the next.

### Hover, steps and pushes

![Simulated drone taking off, hovering at 1 m and recovering from two pushes](docs/img/hover.gif)

*PID. The orange arrow is a 0.03 N s push. The inset follows the drone.*

![Height, sideways position and motor thrust during the flight above](docs/img/hover.png)

These runs include sensor noise, 4 ms of delay and uneven motors. The tests also vary mass by 20%, motor lag by +20% and inertia by +45%. Limits were set before tuning. The table shows the worst result of all these cases.

| | PID | LQR | Limit |
|---|---|---|---|
| Takeoff to 1 m, settling to 2 cm | 3.0 s | 3.7 s | 4 s |
| Takeoff, overshoot | 0.6% | 3.3% | 10% |
| 1 m side step, settling to 2 cm | 3.5 s | 2.5 s | 4 s |
| Error after settling, RMS | 0.4 cm | 0.8 cm | 1 cm |
| 0.015 N s push, largest error | 13 cm | 14 cm | 35 cm |
| 0.015 N s push, back within 5 cm | 0.8 s | 0.8 s | 3 s |

Known limits:

- The controllers get true state plus white noise. There is no estimator until milestone 3.
- The noise, delay and wind levels are estimates. Rotor drag is from the older Crazyflie 2.0 propellers. The inertia was measured on the older 27 g Crazyflie 2.0.
- With the PID, a 0.12 N s push throws it 2.4 m, and it needs about 5 s to recover.
- With the PID, 16 ms of delay flies and 20 ms does not. This has not been flown with the LQR.
- The figure eight is gentle: about 10 degrees of tilt and 63% of motor thrust. It does not test the limits.

## Run it

On Windows, in PowerShell, from the repo folder:

```powershell
py -m venv $env:LOCALAPPDATA\venvs\drone
& $env:LOCALAPPDATA\venvs\drone\Scripts\python.exe -m pip install -r requirements.txt
& $env:LOCALAPPDATA\venvs\drone\Scripts\python.exe -m pytest -q
& $env:LOCALAPPDATA\venvs\drone\Scripts\python.exe -m sim.hover_demo
& $env:LOCALAPPDATA\venvs\drone\Scripts\python.exe -m sim.path_benchmark
& $env:LOCALAPPDATA\venvs\drone\Scripts\python.exe -m sim.path_demo
```

The last three write tables, plots and videos to the console and `out/`.

## Layout

- `control/` controllers, mixer, path and parameters, with no simulator code so it can be ported to C
- `sim/` drone model, wind, simulation runner, benchmark and demos
- `tests/` checks on signs, stability margins and flight performance
- `docs/` plan and decisions

`BUILDLOG.md`, `hardware/`, and the Word, PDF and diagram files in `docs/` are from the first version of this project, a custom STM32 flight controller board. That direction was dropped in December 2026.

## Credits

Drone meshes are from [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie), under the MIT License in [sim/models/bitcraze_crazyflie_2/LICENSE](sim/models/bitcraze_crazyflie_2/LICENSE). Parameters are from the [Bitcraze firmware](https://github.com/bitcraze/crazyflie-firmware) and [Eschmann et al.](https://arxiv.org/abs/2404.07837). Drag coefficients are from [gym-pybullet-drones](https://github.com/utiasDSL/gym-pybullet-drones).
