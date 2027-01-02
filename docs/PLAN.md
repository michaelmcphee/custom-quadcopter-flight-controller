# Plan

Current milestone: **4**, with the last tasks of 3 as filler while parts are in the mail.

We build our own drone: own circuit board, own printed frame, own controller and estimator. JLCPCB solders the parts onto the board.
The design is in [DESIGN.md](DESIGN.md) and the parts are in [SHOPPING.md](SHOPPING.md).
Each milestone ends with something worth showing, so stopping after any of them still leaves a finished piece of work.

| # | Milestone | Done when |
|---|---|---|
| 0 | Environment works | `python -m pytest -q` passes |
| 1 | Hover in simulation | Our own four-motor model and a cascaded PID hold 1 m, recover from a push, and there is a video |
| 2 | Better controller | LQR and PID follow the same path under the same noise and wind, with an error table and plots |
| 3 | State estimation | An EKF flies the simulated drone from noisy sensors instead of true state |
| 4 | Our own drone flies | Our board and frame hover under phone control with Flix firmware, on video. Motors and sensors are measured |
| 5 | Our own code flies it | Our controller and EKF hold position on the real drone, with simulated and real logs on one plot |
| 6 | Target following | The drone keeps a moving target in view, then finds it again after it is hidden |

## Limits on money and time
- Total 500 CAD. Everything for the first drone is about 395 to 445. The boards are the open part, and we see their real price before paying. There is no room for a second batch, and the camera (about 30 to 50) only just fits.
- I place every order myself.
- If our first circuit board does not work, stop and choose: fix it by hand, pay for a second batch (130 to 155), or order the open xiao-s3-drone board, which fits the same frame.

## Milestone 4 tasks
Order matters: measure one motor and finish the checklist before paying for boards.

While waiting for parts
- [x] Design, parts list and a check against manuals and datasheets (`DESIGN.md`, `SHOPPING.md`, `python -m sim.design_check`)
- [x] Final check in [SHOPPING.md](SHOPPING.md), then ordered from Rotor Village, Amazon and DigiKey on 2026-12-30
- [x] Frame, motor fit gauge and motor test stand, ready to print and checked against the parts list (`hardware/frame/frame.py`, `tests/test_frame.py`). Settings are in `DESIGN.md`, Frame
- [x] The bare ESP32 over USB, with its antenna clipped on and nothing else connected. Building, flashing, a 500 Hz log and Wi-Fi work from this PC, on both modules (`firmware/usb_test/`). It showed what can freeze the control loop, see `DESIGN.md`, What the software must handle
- [ ] **Next, at the printer:** print the fit gauge and the test stand. Print the frame once a motor has been tried in the gauge, and set `BORE` first if another ring holds better
- [x] Circuit in KiCad, every part with its JLCPCB number and in stock (`hardware/board/circuit.py`, `tests/test_board.py`)
- [x] Board layout, all parts on one side, with the order files (`hardware/board/layout.py`). Not ordered yet
- [x] Free quote from JLCPCB with the files in `hardware/board/fab/`, steps in `SHOPPING.md`. Every part was found, the preview is right, and the price is inside the estimate

Before paying for boards
- [ ] One motor with propeller in the printed test stand, taped down on a kitchen scale, on a lab supply at 3.5 V and 4.2 V: thrust and current. **Go on only above 26 g at 3.5 V**
- [ ] The checklist "Check before ordering" in `DESIGN.md`, all seven points
- [ ] Order two assembled boards from JLCPCB

On the desk with the real board, propellers off unless stated
- [ ] Check for shorts, then USB only. The ESP32 reads the IMU at 500 Hz and the flow sensor at 50 Hz, and logs to the laptop
- [ ] Board on its foam: tap the frame and log the IMU. It should ring below 120 Hz
- [ ] Sensor noise and bias at rest, and the flow signs and tilt response by hand. Put the values in `OWN_SENSORS`
- [ ] Solder the plug and motors. Battery without propellers: motor order, direction, all off at startup
- [ ] One propeller on, drone clamped on the scale: thrust against duty and battery voltage
- [ ] Motor lag from the sound of a throttle step: propeller pitch over time gives speed, and thrust goes with speed squared
- [ ] Weigh the drone. Put mass, thrust and lag in `OWN_DRONE`, then run the tests, `python -m sim.design_check` and `python -m sim.flight_benchmark` again

Fly
- [ ] Test the stops: lost connection, 60 degrees of tilt, stop button
- [ ] First hover on Flix, low and over something soft. Video to `docs/img/`, `README.md` updated

## Milestone 5, in outline
Port mixer, controller and EKF to C++ and check them against the Python output. Let the biases drift. Measure the loop delay: in simulation the PID flies with 16 ms and not with 18, the LQR with 24 and not with 26.
Then fly in steps: attitude, height, position hold. Compare real logs with the simulation of `OWN_DRONE`.

## Milestone 6, in outline
Swap in the camera version of the ESP32. It streams to the laptop, which finds the target and sends back where to go. The drone still flies itself.

## Milestone 3 tasks (finish while parts are in the mail)
All of it now flies our own drone, `OWN_DRONE` with `OWN_SENSORS`.
- [x] Sensor models with sourced noise and bias: IMU, downward range, optical flow. IMU-only baseline (`python -m sim.sensor_demo`)
- [x] EKF in `control/ekf.py`: write down states and limits first, then predict and update steps, Jacobians checked against finite differences
- [x] EKF listens to a recorded flight: errors in height, velocity and tilt against limits, and a check that its own uncertainty is honest (`python -m sim.estimator_benchmark`)
- [x] EKF in the loop: `simulate` takes an optional `estimator`
- [ ] PID and LQR hover, take a push and take off from the floor on estimated state (`python -m sim.flight_benchmark`). Flown: stable, height passes, but four sideways limits fail from flow noise. Open: what to do about those limits
- [ ] EKF in the path benchmark: table against true state, with sideways drift and yaw drift reported separately
- [ ] Video or plot copied to `docs/img/`, and `README.md` updated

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

Result, five seeds, our own drone with its real frame: PID 1.6 cm RMS and LQR 1.8 cm. The PID is ahead on every drone and seed. On the Crazyflie model it was 1.6 and 1.8 cm.

## Later milestones
Write the task list for a milestone only when it starts.
