# Decisions

Newest first. Add an entry when a choice would be annoying to rediscover.

## 2027-01-02: First program on the ESP32, and what freezes its control loop
**Arduino with ESP32 version 4.0.0,** built with `arduino-cli`. Flix asks for exactly this version, so Flix and our own code share one set of tools. `pyserial` is a new dependency, because the PC needs it to read the USB port. Commands are in `firmware/README.md`.
**The test copies what the drone will do:** a 500 Hz log over USB, and the ESP32 making its own Wi-Fi network, as in Flix. Limits were fixed before the first run.
**Both modules pass now:**

| | Module 1 | Module 2 | Limit |
|---|---|---|---|
| Log lines lost or damaged, of 5000 | 0 | 0 | 0 |
| Log rate on the PC's clock | 500.005 Hz | 500.005 Hz | 500 Hz, within 0.1% |
| Longest 2 ms step, Wi-Fi off and on | 2.00 and 2.07 ms | 2.00 and 2.03 ms | 2.5 ms |
| USB there and back, median | 1.0 ms | 1.0 ms | 5 ms |
| Wi-Fi packets lost, of 500 | 0 | 0 | 1% |
| Wi-Fi there and back, 95% | 7.7 ms | 12.6 ms | 20 ms |
| Wi-Fi signal on the desk | -37 dBm | -43 dBm | -60 dBm |

**The first version failed one limit,** the longest step of the 500 Hz loop with Wi-Fi on. There were three causes:

| Cause | How late | Cure |
|---|---|---|
| Arduino saves the Wi-Fi settings to flash memory at every start. Erasing flash stops both cores | 34 to 38 ms, in 10 of 64 starts and stops | `WiFi.persistent(false)`: 0 of 48 |
| The loop waited for the system tick. Core 0 counts it for both cores, and also runs Wi-Fi | up to 0.5 ms, about every other second | A hardware timer on core 1 wakes the loop: 0.03 ms |
| Arduino handles Wi-Fi events on core 1 with priority 19, and the loop had 10 | up to 0.15 ms | Priority 23: 0.06 ms |

With a PC joining the network, the loop was 0.67 ms late before the first and third cure, and 0.07 ms after both. Which of the two did it was not separated.
The first one matters most. In simulation the PID flies with 16 ms of delay and not with 18. The rules for our own code are in `DESIGN.md`, "What the software must handle". Flix already avoids flash while its motors run.
Not checked: with the IMU, motors or battery connected, Wi-Fi from further away than the desk, and anything longer than about 10 s.

## 2027-01-01: Our circuit board
Drawn, checked and ready for a quote. Nothing is ordered.
**The board is Python code,** like the frame. `circuit.py` has one table with every part and connection, `layout.py` the positions and the copper. Both write normal KiCad files. Every value is in one place, a change shows up in git as a changed line, and the same input gives the same file. The price is a small track finder (A*) of our own, which is enough for 20 thin signals. The wide copper is drawn by hand.
**IMU: MPU-6000 instead of MPU-6050.** The MPU-6050 now costs 20.19 USD, the MPU-6000 13.50. Both share one datasheet and one driver. Only pin 8 has another job, and 3.3 V is right for both, so either fits this board. Two finished boards cost about 71 USD before bare boards, shipping and tax, against 82.
Cheaper chips need JLCPCB's "Standard" service: an ICM-40609-D costs 3.90 but brings the total to 81 to 112 USD. ST's LSM6DSVE is 6.19 and quieter, but I found no datasheet, so its pins cannot be checked. The ICM-42688-P costs 20 and Flix has no driver for it.
**Inductor: Sunlord SWPA4030S1R0NT.** Only 9 of the old one were left.
**Motors switch at 20 kHz, not 25.** 25 kHz lies inside the range where the gyro drives its own sensor. Software only.
**Foam under the board, not O-rings.** O-rings are far too stiff for a 13 g board and would let all vibration through. Racing drone bobbins are worse than nothing. Numbers in `DESIGN.md`, "Why foam", all ESTIMATE. The posts became 1.6 mm shorter and the screws 2 mm longer. The strength of the frame was not calculated again, because only the top of the posts changed.
**The copper resists more than assumed.** The old guess was 3 mohm per motor, and my limit for this layout was the same. The real shapes give 7 to 10 mohm with all four motors on. Steering the signals away from the large currents saved about 1 mohm. The rest is distance: one battery plug has to reach four corners through 35 um of copper. `sim/design_check.py` now uses 10 mohm. Thrust changes by less than 1%, so thicker copper is not worth its price.
JLCPCB's preview shows every part turned the right way, and all 18 part numbers were found.
Not checked: the real board and the real flow sensor cable.

## 2026-12-30: The frame is now Python code (build123d)
Chosen because build123d worked well in my capstone. `hardware/frame/frame.py` draws the frame, the fit gauge and the test stand, and writes the print files. It replaces the design made in Claude's 3D Builds, which could not be rebuilt from this repo.
**One number sets the motor hole:** `BORE` in `sim/parts.py`. The CAD, the simulator and the tests all read it. A test fails if the frame was not rebuilt after a change.
**The shapes are the same.** Frame and stand differ from the old design by 0.000 mm3. The gauge differs only in the font of its raised numbers. PrusaSlicer gives the same plastic, and times within a minute.
**A second Python environment,** because the geometry engine under build123d has no version for Python 3.15 yet. It runs on 3.14. The simulation does not need it.
What we lose: the built-in strength test. The old result still holds while the shape stays the same. Test again before making any wall thinner. The landing test is saved with the old design, not in this repo.

## 2026-12-30: The frame, and what it really weighs
**16.3 g from the slicer, not 13.** A first open frame twisted when one foot landed first. Closing the battery bay into a tube fixed that and cost the weight. The old 1.5 g for the screws was also too low: four steel M3 x 10 are about 3.8 g.
**The drone is now 71 g, not 66.** `OWN_DRONE` has the new mass and inertia, and every benchmark was run again. No limit was moved. All pass on the true state, and the same eight sideways failures remain on the EKF. Thrust to weight falls from between 1.5 and 2.0 to between 1.4 and 1.8.
Path in wind: PID 1.6 cm, LQR 1.8 cm RMS, a little better than before, because the same wind moves a heavier drone less. The PID is ahead in all 40 flights, by 0.1 to 0.2 cm.
If the motor test disappoints, the screws are the first place to save weight, then the frame.
**The simulator shows the print file itself.** So the video, the drawing and the tests cannot drift away from what gets printed.
**The motor hangs upside down in the test stand** and blows up. With the propeller blowing down onto the scale, the air would push on it and hide part of the thrust.
**CAD tool:** first Claude's 3D Builds, replaced the same day by build123d, see above. Its strength test is the only one we have.
Not checked: anything printed, the grip on a real motor, vibration, and every size of a bought part.

## 2026-12-30: No weak options just for show
The PID without feedforward is gone from the benchmark, the plot, the tests and the README. We knew it was worse, so it proved nothing.
From now on, a comparison only has options that could win. The aim is one good drone, not many plots.

## 2026-12-30: Keep the generic 8520 motors
We found no motor of this size with a real datasheet. The best seller table, from Racerstar, gives resistance and stall current but no thrust. The only thrust measurements are from notblackmagic.com. With a 75 mm propeller at 3.5 V, a generic motor gives 30 g and a T-Power gives 44 g. No shop we found sells the T-Power.
We stay with the generic set. It is in stock, comes with matching propellers, and the design already assumes the weaker motor. Our own motor test replaces the datasheet.
If the test shows that they are too weak, look for stronger motors before saving weight. Motors like the T-Power would raise thrust to weight by about 35%, to between 2.1 and 2.7. Taking off 5 g adds only 8%.
Stronger ones are hard to buy. Racerstar's red version was sold out on 2026-12-30, and the page of the black one shows no stock. They also draw more: about 16 A for four T-Power motors at full throttle on a full battery, and the battery plug allows 15 A in bursts.
Brushless motors often come with thrust tables, but each one needs a speed controller. That is a different and more expensive board.

## 2026-12-30: Design check before ordering the parts
The parts were compared with manuals and datasheets where they exist. The motors have none, which is why one gets tested before the boards are ordered. Nothing in the carts was wrong, but one part was missing.
**The ESP32 comes without pins.** DigiKey's sheet says so, the shop listings disagree with each other. One pin strip was added to the order.
**The battery fits.** The maker of the A30 plug says it works in BT2.0 chargers and BT2.0 drones. The charger is for 4.35 V cells, and the battery is sold as HV, the usual name for those. The flow sensor comes with a cable for our plug, according to a manual from another shop. Rotor Village's page lists only the sensor, so look in the box.
**Thrust to weight was too optimistic.** The old 1.9 to 2.4 assumed that the full battery voltage reaches the motors. With the loss in battery, plug, wires and switches it is 1.5 to 2.0. Both controllers were then flown with less and less thrust: they pass every limit on the true state down to 1.2, and every height limit on the EKF. A test now flies 1.25 at 72 g.
**The ESP32 sits 3 mm higher than drawn,** because of the plastic on its pins, so it is level with the propellers. It moved to the middle, which makes the gap 5.4 mm instead of 3.0.
**Added to the circuit:** a transistor that blocks a battery plug soldered backwards, for about 4 USD. xiao-s3-drone has the same one. Without it, that mistake destroys the board.
**The board price is less certain than it looked,** because the IMU chip is listed from 2 to 19 USD. The range is now 95 to 185 CAD.
Not checked: anything on real parts, JLCPCB stock, and the exact loss in the battery.

## 2026-12-30: JLCPCB solders the whole board
This avoids soldering 28 tiny parts by hand. Two finished boards cost about 95 to 145 CAD (ESTIMATE from their fee list), against 14 to 35 for bare boards. The whole project goes from about 340 to 370 CAD to about 360 to 435. The design check above changed that to 355 to 470.
**The IMU and the 5 V supply are now chips on the board,** not modules. They are the same chips as on the modules we had planned, MPU-6050 and TPS61023, so Flix and the simulated sensors still apply.
**The ESP32 stays a plug-in module.** It brings its own USB, 3.3 V supply and antenna, which are the easiest things to get wrong, and the camera version fits the same sockets.
What we lose: modules that can be tested or swapped one at a time. A design mistake now costs a batch, so `DESIGN.md` has a checklist before ordering.
**The ESP32 comes from DigiKey,** although it is the only part from there. Amazon asked 30 CAD for one board, and the page showed the C5 instead of the S3. The version with pins was on backorder, so we solder 14 pins.
**The motor test needs no board and no soldering:** one motor on a lab supply at 3.5 V. Thrust against duty waits for the real board.
The drone gets 2.5 g lighter, 65 g, and the IMU moves from 16 mm to 2 mm from the centre of mass. Rerun in simulation: no limit moved, the same eight sideways failures remain. Path in wind: PID 1.7 cm, LQR 1.9 cm RMS, PID ahead on all eight drones and five seeds. Drift on the EKF is still up to 39 cm in 16 s.
The IMU chip is old and marked "not recommended for new designs". Fine for two boards, wrong for a product.

## 2026-12-29: All code now flies our own drone
`OWN_DRONE` and `OWN_SENSORS` are the default for the controllers, EKF, simulator, benchmarks, demos and tests. Older entries below give Crazyflie numbers.
The Crazyflie stays in `control/params.py`, because its numbers are published. One test flies it, to show that the gains come from the parameters and not from luck. Before the LQR change below, the same Crazyflie flights in the old and new code were identical bit for bit.
**No limit was moved.** Pushes grew with the mass, so they change the speed by about as much as before. The drones in `CASES` now cover what we do not know about ours: mass, motor lag, thrust and inertia.
**Faster height integral in the LQR** (weight 0.07 instead of 0.2, pole at 1.5 instead of 0.5 rad/s). With 20% extra mass, takeoff on the EKF took 4.0 s against a limit of 4 s. It now takes 2.2 s. The cost is phase margin in height, 48 instead of 50 degrees. Chosen from poles and margins before flying it. The path results did not change.
**Path in wind:** PID 1.7 cm, LQR 1.8 cm RMS. The PID is ahead on all eight drones and all five seeds, as before.
**EKF listening, worst of five seeds:** height 0.26 cm, speed 0.06 m/s, tilt 1.1 degrees RMS. Squared error over 20 seeds is 1.00 of what the filter predicts.
**EKF in the loop:** the same four sideways limits fail for both controllers, from flow noise. Hover wander is up to 7 cm and drift up to 39 cm in 16 s.
**Delay:** the PID flies with 16 ms and not with 18. The LQR flies with 24 and not with 26. Hover with one push, one seed.
These results are only as good as the estimates in `OWN_DRONE`. Flow noise and drag are the weakest: the first is set equal to the Flow deck's wander, the second is scaled from the Crazyflie by propeller size.
The range sensor model now decides from the real distance whether it works. Before, noise could fake a reading just below the shortest range.

## 2026-12-29: We build our own drone
Designing and building it is part of the fun, and it shows electronics, mechanics and control in one project. It replaces the Crazyflie as the drone to fly. The simulator followed on the same day, see "All code now flies our own drone".
Cost: about 330 to 365 CAD with tax, shipping and spares, checked on 2026-12-29. A Crazyflie 2.1+ was 240 USD before the radio and Flow deck, so ours does not cost more.
What we lose: a drone that is known to work, and published parameters. We replace them with a bench test and first flights on Flix, so a hardware fault and a bug in our code can never be confused.
Rejected: a ready-made M5Stack StampFly first (about 150 CAD extra, and a second drone to port the code to), and a webcam watching the drone (it only works in one room).

## 2026-12-29: Main choices in the drone design
Details in `DESIGN.md`. `python -m sim.design_check`, `python -m sim.flight_benchmark` and the tests check them.
**8520 brushed motors with 75 mm propellers.** One small MOSFET per motor instead of four speed controllers. On the same measured motor, 75 mm gives 30 g at 3.5 V and 55 mm gives 26 g. Brushed motors wear out, so buy spares.
**Plug-in modules on our own board** instead of bare chips. Everything can be hand-soldered and replaced. Changed on 2026-12-30, see "JLCPCB solders the whole board".
**Straight to a real board, no hand-wired version.** The four motor switches carry up to 13 A, and loose wiring is the least reliable way to do that. The bench test covers the unknowns first.
**Same pin map and holes as xiao-s3-drone**, so its firmware, Flix and its board all remain usable.
**Processor in the middle.** The first layout had it in front, where the propellers would have hit it.
**MPU-6050**, although it is old: cheap, sold everywhere, and supported by Flix and ESP-Drone. Replace it only if its noise turns out to be the limit.
Flix has no license file. We may run it, but no code from it goes in this repo.

## 2026-12-29: First flights on the EKF
Takeoff, push and side step, five drones, three seeds, PID and LQR. Height, takeoff, largest push error and speed error pass. Nothing is unstable.
Four sideways limits fail for both controllers: side step settling, side step RMS, push recovery, and hover RMS (5.4 cm PID, 5.6 cm LQR, limit 5 cm). They are marked as known failures in `tests/test_estimated_flight.py`. The limits were not moved.
Cause: position comes only from adding up flow readings, so the estimate jitters by about 4 cm per sqrt(s) on each axis, and the drone follows it. Half the flow noise gives about half the wander.
Not the cause: a loop problem. With clean readings and the same filter gains, every limit passes on every drone.
A push fades to within 5 cm in 0.7 s (PID) and 0.8 s (LQR) when compared with the same flight without a push, nominal drone, six seeds. That matches flying on the true state.
A faster PID position loop (3.0 instead of 2.2 rad/s) only cuts the wander from 5.2 to 4.2 cm. It does nothing for drift.
The flow noise of 2 counts is what the firmware filter assumes, not a measurement. Measure it on the real drone before trusting these numbers.
Trap: with no flow noise at all, rounding to whole counts hides any speed below 0.1 m/s at 1 m height, and the drone wanders more. Noise-free tests need finer counts.

## 2026-12-29: EKF design
Error-state EKF with 15 states in `control/ekf.py`: position, velocity, a small rotation error, gyro bias, accelerometer bias. The IMU drives the prediction, so the filter needs no mass, thrust or drag, and a wrong mass cannot hurt it.
Readings are used one number at a time, so there is no matrix to invert in C.
No tuning: every noise value is the one in `SENSORS`, and the limits were fixed before the first run.
Listening to the windy path, worst of five seeds: height 0.14 cm, speed 0.07 m/s, tilt 1.2 degrees RMS. Over 20 seeds the squared error is 0.96 of what the filter predicts, where 1 is honest.
This is the best case. The simulated sensors follow the same equations as the filter, the noise is white, the floor is flat and the range sensor has no offset. Expect worse on the real drone.
Biases are modelled as constant, which is true in simulation only. Add a small random walk before milestone 5.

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
**Replaced on 2026-12-29** by "We build our own drone".
The custom flight controller PCB is dropped. It is a common project, it delays all control work until the end, and the goal is controls and autonomy.
What is lost: board layout and hardware bring-up experience. Reopen only if a real need appears that no off-the-shelf board meets.

## 2026-12-27: Drone under 250 g
Transport Canada does not require registration or a pilot certificate under 250 g. Microdrone safety rules still apply.
Replaces the old 5-inch, 750 g target.

## 2026-12-27: Crazyflie as the reference drone
**Replaced on 2026-12-29.** Now only a second drone to test the controllers on, and the source of some estimates.
Chosen for simulation now and as the default purchase later. Reasons: about 29 g, safe indoors, open firmware in C, support for custom controllers, and existing simulators, including one from the manufacturer.
Limits: small payload, and stable position hold needs an extra positioning sensor such as the Flow deck.
Seen on 2026-12-27: Crazyflie 2.1+ at 240 USD, Crazyflie 2.1 Brushless at 480 USD and out of stock until mid January at Bitcraze. The radio and Flow deck cost extra. Not a commitment to buy.

## 2026-12-27: MuJoCo for simulation
Installs with pip on Windows, is fast, and has a Crazyflie model under the MIT License.
The model is from `google-deepmind/mujoco_menagerie`, commit 0b8773a. Its actuators are placeholders: its README says the limits are arbitrary, and the moment signs are negative. Nothing is tuned against it. `sim/quad.xml` has four motor thrusts instead.

## 2026-12-27: Repo stays in OneDrive
Protection: venv and large outputs stay outside sync or out of git, and work is committed and pushed every session so GitHub holds a good copy.
