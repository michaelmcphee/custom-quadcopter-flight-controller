---
name: controller
description: Rules for designing, changing, tuning or comparing a controller or state estimator in this repo. Use for PID, LQR, MPC, EKF, motor mixing, gains or step responses.
---
Before writing code
- Write down the plant model, states, inputs, sample time and limits. Take constants from the parameter file.
- Set numeric targets first: settling time, overshoot, steady-state error, RMS tracking error.

Writing it
- One file per controller in `control/`. A pure `update(state, reference, dt)` style interface with no simulator imports, so it can be ported to C.
- Derive starting gains from the model (pole placement, LQR weights, bandwidth separation). Do not start by guessing.
- Inner loops run faster than outer loops. State the bandwidth of each.
- Handle saturation and integrator windup explicitly.

Checking it, in this order
1. Sign test: a positive error gives a correction in the right direction on every axis.
2. Linear check: closed-loop poles or margins match the design.
3. Nominal simulation, then with motor lag, sensor noise, delay, a push, and mass off by 20 percent.
4. Comparison with the current baseline on identical seeds, in a table.

Report the worst case as well as the best. If the result only works without noise or lag, say so first.
