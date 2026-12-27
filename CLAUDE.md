# Autonomous drone: controls project

Goal: write, simulate and fly our own controllers and estimators on a small quadrotor, then follow a moving target.
Controls is the point. Hardware is bought, not designed.

Read `docs/PLAN.md` for the current milestone and `docs/DECISIONS.md` before you reopen any settled choice.

## Status of older files
The first version of this project (June 2026) was a custom STM32 flight controller PCB on a 5-inch drone. That is dropped.
`BUILDLOG.md`, `hardware/`, and the Word, PDF and diagram files in `docs/` describe it. Treat them as history, not requirements.

## Setup
- Windows. The repo lives in OneDrive on purpose. Do not suggest moving it.
- Keep the Python environment OUTSIDE OneDrive, at `%LOCALAPPDATA%\venvs\drone`. Never create a venv in the repo.
- Large outputs (videos, logs, datasets, trained models) go in `out/`, which git ignores.
- Create the environment: `py -m venv %LOCALAPPDATA%\venvs\drone`, then install `requirements.txt` with that environment's `python.exe`.
- Check everything: run `python -m pytest -q` with that same `python.exe`.

## Layout
- `sim/` simulation, `sim/models/` drone models (third party, do not edit)
- `control/` controllers and estimators, no simulator imports allowed here
- `tests/` pytest, `docs/` plan and decisions, `out/` generated files

## Known traps
- `sim/models/bitcraze_crazyflie_2/cf2.xml` has placeholder actuators. Its own README says the limits are arbitrary.
  Moment authority is only 1e-5 N m, so the drone can barely rotate, and the moment signs are negative.
  Do not tune against it. Use `sim/quad.xml` through `sim/plant.py`, which has four motor thrusts with lag.
- That model is 27 g. The Crazyflie 2.1+ is listed at 29 g. Keep mass as a parameter.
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
