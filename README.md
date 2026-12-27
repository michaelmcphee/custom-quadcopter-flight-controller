# Autonomous drone: controls from scratch

I am writing, simulating and eventually flying my own controllers and estimators on a small quadrotor. The end goal is a drone that follows a moving target and finds it again after it is hidden.

![Simulated drone taking off, hovering at 1 m and recovering from two pushes](docs/img/hover.gif)

*Simulation, not a real flight. The orange arrow is a 0.03 N s push. The inset follows the drone.*

## Status

Milestone 1 of 6 is done: hover in simulation. No hardware has been flown.

| # | Milestone | Status |
|---|---|---|
| 1 | Hover in simulation with a cascaded PID | Done |
| 2 | LQR against PID on the same path, noise and wind | Next |
| 3 | EKF, flying from noisy sensors instead of true state | |
| 4 | Controller and estimator ported to C | |
| 5 | Real flight, compared with simulation | |
| 6 | Follow a target and find it again after it is hidden | |

Details are in [docs/PLAN.md](docs/PLAN.md), and the reasons behind each choice are in [docs/DECISIONS.md](docs/DECISIONS.md).

## How it works

The simulated drone is based on the 29 g Bitcraze Crazyflie 2.1+. It runs in MuJoCo with four separate motor thrusts, each with a limit and a 72 ms lag. Physical constants are in [control/params.py](control/params.py), each with its source.

The controller is three nested loops:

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

## Results

![Height, sideways position and motor thrust during the flight above](docs/img/hover.png)

These runs include sensor noise, 4 ms of delay and uneven motors. The tests also vary mass by 20%, motor lag by +20% and inertia by +45%. Limits were set before tuning.

| | Worst result | Limit |
|---|---|---|
| Hover error, RMS | 0.5 cm | 1 cm |
| 1 m step, settling to 2 cm | 3.6 s | 4 s |
| 1 m step, overshoot | 0.7% | 10% |
| 0.015 N s push, largest error | 12 cm | 35 cm |
| 0.015 N s push, back within 5 cm | 0.7 s | 3 s |

Known limits:

- The controller gets true state plus white noise. There is no estimator until milestone 3.
- The noise and delay levels are estimates. The inertia was measured on the older 27 g Crazyflie 2.0.
- A 0.12 N s push throws it 2.5 m, and it needs more than 5 s to recover.
- 16 ms of delay flies. 20 ms does not.

## Run it

On Windows, in PowerShell, from the repo folder:

```powershell
py -m venv $env:LOCALAPPDATA\venvs\drone
& $env:LOCALAPPDATA\venvs\drone\Scripts\python.exe -m pip install -r requirements.txt
& $env:LOCALAPPDATA\venvs\drone\Scripts\python.exe -m pytest -q
& $env:LOCALAPPDATA\venvs\drone\Scripts\python.exe -m sim.hover_demo
```

The last command writes the video and plot to `out/`.

## Layout

- `control/` controller, mixer and parameters, with no simulator code so it can be ported to C
- `sim/` drone model, simulation runner and demo
- `tests/` checks on signs, stability margins and flight performance
- `docs/` plan and decisions

`BUILDLOG.md`, `hardware/`, and the Word, PDF and diagram files in `docs/` are from the first version of this project, a custom STM32 flight controller board. That direction was dropped in December 2026.

## Credits

Drone meshes are from [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie), under the MIT License in [sim/models/bitcraze_crazyflie_2/LICENSE](sim/models/bitcraze_crazyflie_2/LICENSE). Parameters are from the [Bitcraze firmware](https://github.com/bitcraze/crazyflie-firmware) and [Eschmann et al.](https://arxiv.org/abs/2404.07837).
