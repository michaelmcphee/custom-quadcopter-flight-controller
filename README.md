# Autonomous drone: controls from scratch

I am building a palm-sized quadrotor and writing the controllers and estimators that fly it, tested in simulation first. The end goal is a drone that follows a moving target and finds it again after it is hidden.

The PID below also flies this drone in your browser, on [my website](https://michaelmcphee.github.io/projects/drone/).

![PID and LQR flying the same figure eight in gusty wind, side by side, with their tracking error below](docs/img/path.gif)

*Simulation, not a real flight. Both drones get the same wind and sensor noise. The yellow dot is the target, and the inset is centred on it.*

## Status

Milestones 1 and 2 of 6 are done, both in simulation. The drone, its circuit board and its frame are designed, but nothing has been built or flown yet.

| # | Milestone | Status |
|---|---|---|
| 1 | Hover in simulation with a cascaded PID | Done |
| 2 | LQR against PID on the same path, noise and wind | Done |
| 3 | EKF, flying from noisy sensors instead of true state | Flying in simulation, comparison not finished |
| 4 | My own drone flies: circuit board, printed frame, measured motors | Board and frame designed, ESP32 modules tested, other parts ordered |
| 5 | My own code flies it, compared with simulation | |
| 6 | Follow a target and find it again after it is hidden | |

The next steps are in [docs/PLAN.md](docs/PLAN.md), and the reasons behind each choice are in [docs/DECISIONS.md](docs/DECISIONS.md).

## The drone

![Top and side view of the drone, to scale](docs/img/layout.png)

About 72 g and 155 mm across, with an ESP32-S3, four brushed motors, an IMU, and one small sensor that looks down for height and speed over the floor. I design the [circuit board](hardware/board/) and the [printed frame](hardware/frame/), and a factory solders the parts onto the board. The circuit builds on the open [xiao-s3-drone](https://github.com/AmeyaUpalanchi/xiao-s3-drone).

![The circuit board, drawn by KiCad](docs/img/board.png)

The board is written in Python too. One script holds the circuit, a second places the parts and finds the tracks, and a third calculates the resistance of the finished copper. KiCad's rule checks and the tests find no faults, but it has not been made yet.

On paper it has 1.4 to 1.8 times the thrust it needs to hover, depending on the battery. In simulation both controllers below fly it, also with 20% more mass or 50% more motor lag than planned. The full design is in [docs/DESIGN.md](docs/DESIGN.md) and the parts are in [docs/SHOPPING.md](docs/SHOPPING.md).

## How it works

The simulated drone is the one I designed, drawn from the same frame file that goes to the printer. It runs in MuJoCo with four separate motor thrusts, each with a limit and a lag. Physical constants are in [control/params.py](control/params.py), each with its source.

Most of those numbers are estimates until I can measure the real drone. So every test also flies drones that are heavier, lighter, weaker or slower than planned, and the controllers are not told. The same code also flies a 29 g Bitcraze Crazyflie 2.1+, whose numbers are published.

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

The height integral has to learn the real weight, because the planned one is a guess. Making it three times faster cut the slowest takeoff on the drone's own sensors from 4.0 s to 2.2 s. It cost 2 degrees of phase margin.

## Results

### Figure eight in gusty wind

Both controllers know the path's velocity and acceleration. Each number covers five seeds of noise and wind, with 4 ms of delay and uneven motors.

| RMS error | PID | LQR |
|---|---|---|
| As designed | **1.6 cm** | 1.8 cm |
| Mass +20% | **1.4 cm** | 1.6 cm |
| Mass -20% | **2.0 cm** | 2.2 cm |
| Motor lag +50% | **1.6 cm** | 1.8 cm |
| Thrust limit -20% | **1.6 cm** | 1.8 cm |
| Inertia +45% | **1.6 cm** | 1.8 cm |

![Path from above and tracking error over time for each controller](docs/img/path.png)

- **LQR did not beat a well-tuned PID.** The PID is ahead by about 0.2 cm on every drone and every seed.
- **An early LQR win was a PID bug.** On the Crazyflie model with 20% extra mass, the PID first scored 2.9 cm and lost. Its tilt formula wrongly included the height integral, so the heavy drone tilted too little. With that fixed, it scores 1.4 cm.
- **The LQR is gentler on the motors.** Its commands change about half as much from one step to the next.

### Hover, steps and pushes

![Simulated drone taking off, hovering at 1 m and recovering from two pushes](docs/img/hover.gif)

*PID. The orange arrow is a 0.07 N s push, which changes the speed by about 1 m/s. The inset follows the drone.*

![Height, sideways position and motor thrust during the flight above](docs/img/hover.png)

These runs include sensor noise, 4 ms of delay and uneven motors. The tests also vary mass by 20%, motor lag from -30% to +50%, inertia from -30% to +45%, and cut the thrust limit by 20%. Limits were set before tuning. The table shows the worst result of all these cases.

| | PID | LQR | Limit |
|---|---|---|---|
| Takeoff to 1 m, settling to 2 cm | 3.1 s | 2.0 s | 4 s |
| Takeoff, overshoot | 0.6% | 1.0% | 10% |
| 1 m side step, settling to 2 cm | 3.5 s | 2.5 s | 4 s |
| Error after settling, RMS | 0.4 cm | 0.3 cm | 1 cm |
| 0.035 N s push, largest error | 12 cm | 13 cm | 35 cm |
| 0.035 N s push, back within 5 cm | 0.7 s | 0.8 s | 3 s |

Known limits:

- In these results the controllers get the true state plus white noise, not an estimate from sensors.
- On its own simulated sensors, through the EKF, the drone is stable and holds its height. But nothing measures sideways position, so it drifts up to 40 cm in 16 s and misses four of the sideways limits.
- The noise, delay and wind levels are estimates. Mass and inertia are calculated from a parts list. Motor lag is the Crazyflie's, and rotor drag is scaled up from it.
- A 0.27 N s push throws it 2.2 m (PID) or 2.4 m (LQR), and it needs 4 to 5 s to recover.
- The PID flies with 16 ms of delay and not with 18. The LQR flies with 24 ms and not with 26.
- The figure eight is gentle: 11 degrees of tilt and 64% of motor thrust. It does not test the limits.

## Run it

On Windows, in PowerShell, from the repo folder:

```powershell
py -m venv $env:LOCALAPPDATA\venvs\drone
& $env:LOCALAPPDATA\venvs\drone\Scripts\python.exe -m pip install -r requirements.txt
& $env:LOCALAPPDATA\venvs\drone\Scripts\python.exe -m pytest -q
& $env:LOCALAPPDATA\venvs\drone\Scripts\python.exe -m sim.design_check
& $env:LOCALAPPDATA\venvs\drone\Scripts\python.exe -m sim.flight_benchmark
& $env:LOCALAPPDATA\venvs\drone\Scripts\python.exe -m sim.estimator_benchmark
& $env:LOCALAPPDATA\venvs\drone\Scripts\python.exe -m sim.hover_demo
& $env:LOCALAPPDATA\venvs\drone\Scripts\python.exe -m sim.path_benchmark
& $env:LOCALAPPDATA\venvs\drone\Scripts\python.exe -m sim.path_demo
```

The last six print tables and save plots and videos in `out/`.

## Layout

- `control/` controllers, mixer, path and parameters, with no simulator code so it can be ported to C
- `sim/` drone model, parts list, sensors, wind, simulation runner, benchmarks and demos
- `hardware/frame/` the frame and the motor test parts, drawn in Python with build123d, and their print files
- `hardware/board/` the circuit board: scripts, KiCad files and order files
- `firmware/` programs for the ESP32, so far a test of the bare module
- `tests/` checks on signs, stability margins, flight performance, the print file, the circuit board and the ESP32 test
- `docs/` plan, drone design, shopping list and decisions

The oldest commits are from the first version of this project, a custom STM32 flight controller board for a bigger drone. That design was dropped in December 2026.

## Credits

Motor thrust is from [notblackmagic.com](https://notblackmagic.com/projects/motor-test-stand/). Crazyflie parameters are from the [Bitcraze firmware](https://github.com/bitcraze/crazyflie-firmware) and [Eschmann et al.](https://arxiv.org/abs/2404.07837), and its drag from [gym-pybullet-drones](https://github.com/utiasDSL/gym-pybullet-drones). The Crazyflie model in `sim/models/` is from [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie), under the MIT License in [sim/models/bitcraze_crazyflie_2/LICENSE](sim/models/bitcraze_crazyflie_2/LICENSE).

## License

The code and the frame are under the [MIT License](LICENSE). The circuit board in `hardware/board/` is under [CERN-OHL-S-2.0](hardware/board/LICENSE), because the circuit follows xiao-s3-drone.
