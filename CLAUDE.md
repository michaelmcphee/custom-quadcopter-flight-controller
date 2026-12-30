# Autonomous drone: controls project

Goal: build our own small quadrotor, fly it on our own controllers and estimators, then follow a moving target.
Controls is still the point. We design the circuit board and the printed frame. JLCPCB solders the board. We buy motors, battery, the ESP32 module and the flow sensor.

Read `docs/PLAN.md` for the current milestone, `docs/DESIGN.md` for the drone, and `docs/DECISIONS.md` before you reopen any settled choice.

## Status of older files
The first version of this project (June 2026) was a custom STM32 flight controller PCB on a 5-inch drone. That is dropped. The new drone is a different design, see `docs/DESIGN.md`.
`BUILDLOG.md`, `docs/bom.xlsx`, and the Word, PDF and diagram files in `docs/` describe it. Treat them as history, not requirements.

## Setup
- Windows. The repo lives in OneDrive on purpose. Do not suggest moving it.
- Keep the Python environment OUTSIDE OneDrive, at `%LOCALAPPDATA%\venvs\drone`. Never create a venv in the repo.
- Large outputs (videos, logs, datasets, trained models) go in `out/`, which git ignores.
- Create the environment: `py -m venv %LOCALAPPDATA%\venvs\drone`, then install `requirements.txt` with that environment's `python.exe`.
- Printed parts: `hardware/frame/frame.py` needs its own environment at `%LOCALAPPDATA%\venvs\cad`, on Python 3.14, see `docs/DESIGN.md`, Frame. Sizes come from `sim/parts.py`. After changing one, run `frame.py`, then the tests.
- Check everything: run `python -m pytest -q` with that same `python.exe`. Faster, about 1 minute: `test_flight.py`, `test_path.py`, `test_ekf.py`, `test_estimated_flight.py` and the rest as five runs at the same time.

## Layout
- `sim/` simulation, `sim/models/` drone models (third party, do not edit)
- `control/` controllers and estimators, no simulator imports allowed here
- `hardware/frame/` our own frame and motor test parts, `hardware/board/` our own board, once it exists
- `tests/` pytest, `docs/` plan, design, shopping list and decisions, `out/` generated files

## Known traps
- `sim/models/bitcraze_crazyflie_2/cf2.xml` has placeholder actuators. Its own README says the limits are arbitrary.
  Moment authority is only 1e-5 N m, so the drone can barely rotate, and the moment signs are negative.
  Do not tune against it. Use `sim/quad.xml` through `sim/plant.py`, which has four motor thrusts with lag.
- That model is 27 g. The Crazyflie 2.1+ is listed at 29 g. Keep mass as a parameter.
- `OWN_DRONE` and `OWN_SENSORS` in `control/params.py` are the default everywhere, and mostly ESTIMATE until measured. `CRAZYFLIE` is only a second drone for tests. Older entries in `docs/DECISIONS.md` give Crazyflie numbers.
- Weights and places of parts live in `sim/parts.py`. A test fails if `OWN_DRONE` no longer matches them.
- Our drone: M1 and M3 turn counterclockwise, as in the simulator and Flix. The xiao-s3-drone firmware assumes the opposite.
- Flix has no license file. Run it, never copy its code here.
- DigiKey, Amazon.ca and eBay.ca block automated browsing. JLCPCB and LCSC pages hide price and stock. Ask the owner for a screenshot. Listings contradict each other, so check what is in the box on the maker's or shop's own sheet.
- MuJoCo quaternions are [w, x, y, z]. SciPy defaults to [x, y, z, w].
- Markers drawn with `mjv_initGeom`: a cylinder takes [radius, half length, 0], and an arrow from `mjv_connector` draws at half length.

## Working rules
- SI units and radians in code. World frame is x forward, y left, z up. State it in any new module.
- Physical constants live in one parameter file, each with a source comment. Mark guesses as `ESTIMATE`. Never invent a number.
- A controller is not done until a test checks numbers (settling time, overshoot, RMS error), not just "it ran".
- Always compare against the simplest baseline, under the same noise and disturbance seeds.
- Say plainly what was run, what was not, and what failed. Do not report a result you did not produce this session.
- Prefer the simplest option that meets the milestone. No new dependency or framework without a reason in `docs/DECISIONS.md`.
- Explain the control theory behind a change in a few sentences. The owner must be able to defend it in an interview.
- Writing style: short, direct sentences, no em dashes, no filler.

## Ask first
- Buying anything, flashing or flying hardware, `git push`, deleting files, or changing the plan.
