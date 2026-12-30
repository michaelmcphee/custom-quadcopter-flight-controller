# Drone design, version 1

A palm-sized quadrotor that we build ourselves: own circuit board, own printed frame, own code.
The board comes from the factory (JLCPCB) with its parts soldered on. Bought separately: motors, propellers, battery, and two small modules that plug in, the processor and the flow sensor.

Nothing is built yet. Weights marked ESTIMATE and all flight numbers are calculations. `python -m sim.design_check` reproduces the numbers on paper and `python -m sim.flight_benchmark` the flights.
What to buy is in [SHOPPING.md](SHOPPING.md).

![Top and side view of the drone, to scale](img/layout.png)

## Numbers

| | Value | Where it comes from |
|---|---|---|
| Mass | 71 g | Parts list in `sim/parts.py`. The frame is from the slicer. Processor, antenna and wiring weights are ESTIMATE |
| Size | 80 mm between motors, 155 mm across the propellers | Our choice |
| Thrust, all four motors | 120 g with 3.5 V at the motors, 154 g with 4.2 V | [Measured by notblackmagic.com](https://notblackmagic.com/projects/motor-test-stand/) on a generic motor of this size with a 75 mm propeller |
| Thrust to weight, full throttle | 1.8 on a full battery, 1.6 half empty, 1.4 nearly empty | Same, after the voltage lost in battery, plug, wires and switches. That loss is an ESTIMATE, 0.4 to 0.5 V with all four motors full on |
| Hover current | about 4.7 A | Same measurements, plus 1.1 W of electronics |
| Largest current | about 13 A for short moments | Same. The battery plug is rated for 9 A continuous and 15 A in bursts |
| Hover time | about 5.4 minutes, 4 to 5 is more likely in use | Uses 80% of the battery |

Shop listings claim up to 45 g per motor. The measurement says 30 to 38 g, so the design uses 30 g. The same test measured a stronger brand, T-Power, at 44 to 56 g and 3.9 to 4.8 A each, but we found no shop that sells it.
In simulation both controllers still pass every limit at 78 g with a thrust to weight of only 1.25, on the true state. So a weak battery costs margin, not the project. For comparison, the Crazyflie has 1.7 with the numbers in `control/params.py`.

### Does it fly in simulation?
Takeoff, push, 1 m side step, with noise, delay and uneven motors. Worst of three seeds and all the drones below.
The controllers only know the design values. The simulated drone was also flown with 20% more or less mass, 20% less thrust, motor lag from 50 to 110 ms, and inertia from -30% to +45%.

| | PID | LQR | Limit |
|---|---|---|---|
| Takeoff, settling to 2 cm | 3.1 s | 2.0 s | 4 s |
| Error after takeoff, RMS | 0.2 cm | 0.1 cm | 1 cm |
| Side step, settling to 2 cm | 3.5 s | 2.5 s | 4 s |
| Push, back within 5 cm | 0.7 s | 0.8 s | 3 s |
| Most motor thrust used, on the drone with 20% less | 97% | 99% | 100% |

These are with the true state plus noise. On its own sensors through the EKF it is stable, passes every height limit and drifts up to 40 cm sideways in 16 s.
The sideways limits still fail there, for the same reason as before: see `DECISIONS.md`, "First flights on the EKF".

## Open designs we build on

| Design | What we use it for | License |
|---|---|---|
| [xiao-s3-drone](https://github.com/AmeyaUpalanchi/xiao-s3-drone) | **Circuit, pin map and hole pattern.** Same processor module, motors, propellers and flow sensor. Its board is the fallback if ours fails, but it needs a separate GY-521 IMU module. New project with few users, so check everything | Hardware CERN-OHL-S-2.0, firmware GPL-3.0 |
| [Flix](https://github.com/okalachev/flix) | **First flights**, to prove the hardware before our own code runs on it. Simple code, flown by many people | No license file, so run it but do not copy its code here |
| [ESP-FLY](https://github.com/Seeed-Projects/Co-Create_ESP-FLY) | Second example of the same processor and IMU in the air. Smaller motors | GPL-3.0 |
| [ESP-Drone](https://github.com/espressif/esp-drone) | How the Crazyflie code was moved to this processor, flow sensor included | GPL-3.0 |
| [LiteWing](https://github.com/Circuit-Digest/LiteWing) | KiCad files to look at | Non-commercial, look only |

Our board files get the CERN-OHL-S-2.0 license, because the circuit follows xiao-s3-drone.

## Circuit

| Block | Parts | Connections |
|---|---|---|
| Battery | Pads for the BT2.0 plug, AON7423 P-channel MOSFET, 4.7 kohm, 3 x 47 uF, 100 nF | Plug + to the drain, source to VBAT, gate to ground through 4.7 kohm. If the plug is soldered backwards, the transistor stays off and nothing burns. Capacitors close to it, between VBAT and ground |
| Motor switch, 4 times | IRLML6244 MOSFET, SS34 diode, 100 ohm, 4.7 kohm, 100 nF | Motor between VBAT and MOSFET drain, source to ground. Pin to gate through 100 ohm. 4.7 kohm from gate to ground. Diode across the motor, stripe (cathode) to VBAT. 100 nF across the motor |
| 5 V supply | TPS61023, 1 uH, 10 uF in, 2 x 22 uF out, 100 kohm and 13 kohm, SS34 diode | VBAT in, enable tied to VBAT. 100 kohm from output to feedback, 13 kohm from feedback to ground: 0.595 V x (1 + 100/13) = 5.17 V. Out through the diode (stripe towards the ESP32) to the 5 V pin and the flow sensor |
| Processor | Seeed XIAO ESP32-S3, pins soldered on by us, on two 7-pin sockets. Its Wi-Fi antenna clips on | See the pin map |
| IMU | MPU-6050 chip, 2 x 100 nF, 2.2 nF, 10 nF, 2 x 4.7 kohm | VDD and VLOGIC to 3.3 V, with 100 nF and 10 nF. REGOUT 100 nF and CPOUT 2.2 nF to ground. AD0, FSYNC and CLKIN to ground. 4.7 kohm from SDA and from SCL to 3.3 V. INT to D8 |
| Flow and range | MicoAir MTF-02P, under the deck, on a 4-pin 1 mm plug (SH 1.0) | Lenses towards you and plug on the right, its pins are Tx, Rx, 5 V, ground from top to bottom. Tx goes to our RX and Rx to our TX. 115200 baud, 50 readings per second. Made for 4.0 to 5.0 V, gets about 4.9 V |
| Battery voltage | 2 x 100 kohm, 100 nF | Halves VBAT for the D1 pin |

The IMU circuit is from its [datasheet](https://www.mikrocontroller.net/attachment/236856/MPU-6050.pdf), sections 7.2 and 7.3. The 5 V circuit is from the [TPS61023 datasheet](https://www.ti.com/lit/ds/symlink/tps61023.pdf), section 8.2, with other resistors for 5.17 V instead of 5 V. It is the same chip as on the Adafruit 4654 module.

| XIAO pin | GPIO | Use |
|---|---|---|
| D0 | 1 | M4, front left |
| D1 | 2 | Battery voltage |
| D2 | 3 | M3, back left |
| D3 | 4 | M1, front right |
| D4, D5 | 5, 6 | IMU SDA, SCL |
| D6 | 43 | Free. Sends text at startup, so never a motor |
| D7 | 44 | M2, back right |
| D8 | 7 | IMU interrupt, optional |
| D9, D10 | 8, 9 | Flow sensor TX, RX |

Why it is like this:
- **The diode across each motor** carries the motor current when the switch turns off. Without it, the voltage spike destroys the MOSFET.
- **4.7 kohm on every gate** keeps the motors off while the chip starts. GPIO44 has a weak internal pull-up at startup. With 10 kohm the gate could reach about 0.6 V, and this MOSFET may start to conduct at 0.5 V. With 4.7 kohm it stays near 0.3 V.
- **M2 stays off GPIO7**, although that pin is quieter, because the camera version of the module shares GPIO7 to 9 with its memory card slot.
- **The 5 V supply** keeps the processor alive when the motors pull the battery down. The diode stops USB power from running back into it.
- **USB powers everything except the motors**, so code can be tested on the desk with no battery. Do not plug in both until we have measured that it is safe.
- **MOSFET heat:** at full thrust about 0.2 W from resistance and 0.1 to 0.2 W from switching at 25 kHz. The part is rated for 1.3 W on a board with enough copper.
- **Plugging in the battery** makes the voltage overshoot to about 5 to 6 V for a moment (ESTIMATE). The 5 V chip survives 7 V.
- **13 A** needs wide copper areas for battery and ground on both sides, not thin tracks.
- **The IMU sits in the middle of the board,** under the ESP32 and about 3 mm from the centre of mass. Rotation then hardly shows up as false acceleration, so the EKF needs no correction for it.

Motor directions seen from above: M1 and M3 counterclockwise, M2 and M4 clockwise. Motors with red and blue wires usually turn clockwise, black and white counterclockwise, according to Flix and xiao-s3-drone. Check it with a battery before gluing anything. Same as our simulator and Flix. **xiao-s3-drone uses the opposite**, so its firmware needs the yaw sign flipped.

## Board
50 x 50 mm, two layers, 1.0 mm thick. Four M3 holes on a 42.27 mm square, the same as xiao-s3-drone, so either board fits the frame.
**All 47 parts are soldered by JLCPCB**, with its cheaper "Economic" service. Its [rules](https://jlcpcb.com/capabilities/pcb-assembly-capabilities): parts on one side only, 2 to 50 boards, 0.8 to 1.6 mm thick.

| Part | Count | JLCPCB number | Type |
|---|---|---|---|
| MPU-6050 IMU | 1 | C24112 | Extended |
| TPS61023 5 V chip | 1 | C919459 | Extended |
| 1 uH inductor, 4 x 4 mm, saturates at 5.3 A | 1 | C5291823 | Extended |
| IRLML6244 MOSFET, the Infineon one | 4 | C143946 | Extended |
| AON7423 MOSFET, protects against a reversed plug | 1 | C99711 | Extended |
| SS34 diode | 5 | C8678 | Basic |
| 4-pin 1 mm plug for the flow sensor | 1 | C160404 | Extended |
| 7-pin socket, 8.5 mm tall | 2 | C2897370 | Extended |
| 47 uF 10 V, 1206 | 3 | C96123 | Basic |
| 22 uF 25 V, 0805 | 2 | C45783 | Basic |
| 10 uF 25 V, 0805 | 1 | C15850 | Basic |
| 100 nF 50 V, 0805 | 8 | C49678 | Basic |
| 100 kohm 1%, 0805 | 3 | C149504 | Basic |
| 4.7 kohm 1%, 0805 | 7 | C17673 | Basic |
| 100 ohm, 13 kohm 1%, 2.2 nF, 10 nF | 4, 1, 1, 1 | choose while drawing the circuit | |

Each Extended type costs about 3 USD extra per order. Stock was not visible for most parts, so check it while drawing and again on the order day.
**Look up the IMU first.** Listings for the same chip go from 2 to 19 USD, and it is an old part. If it is expensive or gone, choose another one before drawing the layout.

### Check before ordering
Nothing on this board can be swapped by hand easily, so a mistake costs a whole batch. In this order:
1. Both rule checks in KiCad are clean.
2. Every pin of the IMU, 5 V chip, MOSFET and diode compared with its datasheet, one by one. Library symbols can be wrong.
3. Pin order at the flow sensor plug, measured through the real cable with a multimeter. The [manual](https://www.rotorama.cz/assets/docs/244d757fe90b4e41882c907537198667/50812-1/manual-mtf-02p-en.pdf) shows the order on the sensor, but a cable can reverse it, and swapping 5 V and ground can destroy the sensor.
4. The ESP32 socket spacing measured on the real module.
5. Position and rotation of every part in JLCPCB's preview, above all the IMU, diodes and MOSFETs.
6. The board outline and holes test-printed on paper and laid on the frame.
7. The owner sees the final price and orders.

## Assembly
About 25 solder joints are left: 14 pins on the ESP32, 8 motor wires, and 2 to 4 for the battery plug.

1. **Motor test, before ordering boards.** Put one motor with its propeller in the printed test stand, on a kitchen scale. Close the cable tie, tape all three feet down, and set the scale to zero. The motor hangs upside down and blows up, so the reading rises by the thrust. If it falls, stop: the polarity or the propeller is wrong. Clip it to a lab power supply at 3.5 V that can give 4 A. Read thrust and current. No soldering. Without a lab supply: solder a battery plug to two wires and read the voltage while it runs.
2. **Board arrives.** Look for damage, check VBAT to ground for a short. Cut two pieces of 7 from the pin strip and solder them to the ESP32 while they sit in a breadboard, which keeps them straight. Clip on its antenna. Plug it in, then USB only. Read the IMU and the flow sensor.
3. **Battery plug:** 2 joints at the board, or 4 with wires in between. Thick metal, so use a hot iron. Never solder with a battery connected. Check + and - with a multimeter before the first battery goes in.
4. **Frame:** press in the motors with their wires through the window at the foot, into the arm. Stick the flow sensor under the two shelves with foam tape. Screw on the board with a rubber ring under and over it, and solder the 8 motor wires. Plug in the flow sensor. Put the battery in with one rubber band, over the roof and back under the battery.
5. **Propellers last,** after the direction, order and stop tests.

## Frame
Files are in `hardware/frame/`. `tests/test_frame.py` checks `frame.stl` against the parts list. All three parts are drawn in Python, in `hardware/frame/frame.py`. A [3D view](https://claude.ai/artifact/VmB8Mj3uribpD61dnfpyC8) from 2026-12-30 shows the same shape, and only the owner can open it. It does not follow later changes.

| Print | Plastic | Time | Settings in PrusaSlicer, for the MK3S |
|---|---|---|---|
| `fit_gauge.stl` | 4.5 g | 30 min | 0.20 mm QUALITY, PLA, nothing else |
| `thrust_stand.stl` | 23 g | 2 h 50 | Same, with 3 perimeters, 40% infill and a **5 mm brim** |
| `frame.stl` | 16.3 g | 2 h 20 | 0.20 mm QUALITY, PLA. Keep 2 perimeters, a third one hangs loose at the battery roof |

All three lie flat as they are and need no supports. PrusaSlicer warns about long bridges on the frame. They are 19 mm, over the battery, with a wall at both ends.
**Print the gauge and the stand first, and the frame only after the motors arrive.** Push a motor into all three rings of the gauge. The frame has 8.5 mm. If another ring holds better, set `BORE` in `sim/parts.py` to its number and rebuild. Tried with 8.4 and 8.6: both rebuild and pass the frame tests.

Rebuild the print files, then run `tests/test_frame.py` in the normal environment:

```powershell
& $env:LOCALAPPDATA\venvs\cad\Scripts\python.exe hardware/frame/frame.py
```

The CAD environment needs Python 3.14. On a new computer:

```powershell
py -3.14 -m venv $env:LOCALAPPDATA\venvs\cad
& $env:LOCALAPPDATA\venvs\cad\Scripts\python.exe -m pip install -r hardware/frame/requirements.txt
```

- One printed piece: hollow arms of thin 12 mm tall walls, four motor grips that also act as legs, and a closed tube in the middle for the battery. The tube is what keeps it from twisting. Limit 18 g. The frame that xiao-s3-drone flies is the same size and weighs 22 g in TPU.
- **Strength, on the computer only:** landing on one foot from about 0.5 m, 50 N up and 15 N sideways, uses 60% of the strength of good PLA. That is a factor of 1.68 against a target of 1.5. A poor print has 0.88, so it would break, first at the top of an arm next to a board screw. Vibration, heat and repeated crashes were not looked at.
- The ESP32 sits in the middle, 5 mm from the propeller circles. On its socket it reaches as high as the propellers, and the camera version higher, so nothing may move it sideways. A test checks this.
- The Wi-Fi antenna sticks to the front wall, away from the copper of the board. Two holes there tie its cable down, clear of the propellers.
- 4 mm of air between the arms and the board, because the socket pins stick out about 2 mm underneath. The posts are 1.4 mm shorter than that, for the rubber rings. xiao-s3-drone reports less drift with them, because motor vibration reaches the IMU less.
- Four M3 x 10 screws cut their own thread in the posts. No nuts. Turn them in slowly.
- The battery slides in crosswise, with 3 mm of space under it, and moves sideways to balance the drone. The flow sensor looks down behind it.
- PLA is fine to start with. It softens near 60 C, so if hot motors loosen the grips, reprint in PETG.

## What the software must handle
- The flow sensor gives no usable reading below 8 cm, and needs more than 60 lux of light and a floor with some texture.
- It arrives set to AUTO, which looks for known flight controllers. Our code has to switch it to its Micolink protocol with a command. The solder pads on its back cannot select that one. Its front is the edge with the two range lenses.
- It reports speed divided by height in whole cm/s. Whether it already removes rotation is not documented. Test it by tilting it by hand.
- Its noise is not published. The value in `OWN_SENSORS` is an ESTIMATE.
- The accelerometer may be off by 50 mg in x and y ([datasheet](https://www.mikrocontroller.net/attachment/236856/MPU-6050.pdf), section 6.2), which looks like 3 degrees of tilt. Calibrate it on six sides before flying. `OWN_SENSORS` assumes that leaves 20 mg.

## Risks, most serious first
1. **Motor quality.** Cheap motors vary. Measure one before ordering the board. Below 26 g at 3.5 V, change the motors.
2. **Motor lag is unknown.** 50 to 110 ms flies in simulation. Measure it.
3. **The circuit board we designed has a mistake and does not work.** It is a first version. A second batch costs about 95 to 185 CAD, which could break the 500 CAD budget. That is why there is a checklist above. Fallback: the xiao-s3-drone board fits the same holes, but needs a GY-521 module and hand soldering.
4. **Weight.** The real frame and steel screws brought it from 66 to 71 g. On a nearly empty battery, thrust to weight is only 1.4. The simulated drone still flies at 1.25, but there is little to spare, so nothing more goes on it. Weigh every part as it arrives.

## Safety
- Propellers off for every desk test except thrust, where the motor or drone is clamped down. Eye protection whenever they are on.
- Motors must stop on lost connection, on more than 60 degrees of tilt, and on a stop button. Test all three before the first flight.
- Charge in the LiPo bag, on something that cannot burn, and stay in the room. Do not use a swollen or dented battery.
- Under 250 g, Canada requires [no registration or pilot certificate](https://tc.canada.ca/en/aviation/drone-safety/learn-rules-you-fly-your-drone/microdrones). Airspace and safety rules still apply outdoors.
