# Plan

Current milestone: **3**

Each milestone ends with something worth showing, so stopping after any of them still leaves a finished piece of work.

| # | Milestone | Done when |
|---|---|---|
| 0 | Environment works | `python -m pytest -q` passes on the owner's computer |
| 1 | Hover in simulation | Our own four-motor model and a cascaded PID hold 1 m, recover from a push, and there is a video |
| 2 | Better controller | LQR and PID follow the same path under the same noise and wind, with an error table and plots |
| 3 | State estimation | An EKF flies the drone from noisy simulated sensors instead of true state |
| 4 | Real-time code | Controller and estimator ported to C and matching the Python output in tests |
| 5 | Real flight | Our controller hovers a real drone, with simulated and real logs on one plot |
| 6 | Target following | The drone keeps a moving target in view, then finds it again after it is hidden |

## Hardware gate
Buy nothing before milestone 3 passes. Milestones 0 to 4 cost nothing.
Default choice is a Crazyflie 2.1+ (see `DECISIONS.md`). Recheck price and stock at that time.

## Milestone 1 tasks
- [x] Parameter file: mass, inertia, arm length, motor thrust and torque limits, motor lag, each with a source
- [x] Our own model file with four motor thrusts, plus tests for hover thrust and the sign of roll, pitch and yaw
- [x] Motor mixer with saturation, plus tests
- [x] Cascaded PID: rate, attitude, then altitude and position
- [x] Hover and push-recovery test with numeric limits
- [x] Video and step-response plot in `out/`, best one copied to `docs/img/`
- [x] Rewrite `README.md` around the new goal, using that video

## Milestone 2 tasks
- [x] Shared test: figure-eight path, wind with rotor drag, error table and plot, PID baseline (`python -m sim.path_benchmark`)
- [x] LQR design in `control/lqr.py`: model with motor lag and integral states, weights, sign test, pole and margin tests
- [x] LQR passes the same step and push tests as the PID, with all imperfections
- [x] LQR added to the path benchmark, with table and plot. Report it even if the PID wins.
- [x] Side-by-side video in `out/`, best one copied to `docs/img/`, and `README.md` updated

Result, five seeds: PID 1.6 cm RMS and LQR 1.8 cm on the nominal drone. The PID is ahead on every drone and seed.

## Milestone 3 tasks
- [x] Sensor models with sourced noise and bias: IMU, downward range, optical flow. IMU-only baseline (`python -m sim.sensor_demo`)
- [ ] EKF in `control/ekf.py`: write down states and limits first, then predict and update steps, Jacobians checked against finite differences
- [ ] EKF listens to a recorded flight: errors in height, velocity and tilt against limits, and a check that its own uncertainty is honest
- [ ] EKF in the loop: PID and LQR hover, take a push and take off from the floor on estimated state
- [ ] EKF in the path benchmark: table against true state, with sideways drift and yaw drift reported separately
- [ ] Video or plot copied to `docs/img/`, and `README.md` updated

## Later milestones
Write the task list for a milestone only when it starts.
