# Pendubot simulation handoff

The plant is built and tested in MATLAB and Simulink. No controllers are in the repo yet.

## Run it
You need MATLAB and Simulink. Later steps also need Control System, Fuzzy Logic, Model Predictive Control and Optimization Toolbox, so check yours with `ver`. Wesley used R2026b, and an older release may not open the `.slx` file.

```matlab
cd matlab
validate_plant          % 6 PASS lines, 3 figures

cd ../simulink
init_pendubot           % run this before opening the model by hand
test_simulink_plant     % 3 PASS lines, 2 figures
open_system('pendubot_plant')
```

If the model won't open, run `build_plant_model(true)` to rebuild it. This replaces any hand edits to the model.

## Convention, do not change
- `q1`: link 1 angle from vertically **up**. `q2`: link 2 angle **relative** to link 1.
- Positive rotates from up toward +x (clockwise).
- `x = [q1; q2; q1dot; q2dot]`. Upright is all zeros, hanging is `q1 = pi`.
- Motor torque `tau` acts on joint 1 only.
- Ignore the angles in portfolio Figure 2. They use a different convention.

## Not real data yet
- Masses, centers of mass and inertias are solid-bar placeholders, not CAD.
- The 3 N·m torque limit and 0.002 N·m·s/rad shoulder friction are assumptions.

## Your next steps
1. Read `docs/derivation.md` and check the equations.
2. Put the six CAD values in `matlab/params.m` (marked `TODO CAD`) and update `p.massSource`. Inertia is about each link's center of mass, about the axis parallel to the joint. Include parts that move with the link, such as encoder 2 and the coupling on link 1.
3. Rerun `validate_plant` and `test_simulink_plant`. Everything should still pass.
4. Continue with energy swing-up and switching to balance, then LQR, PID, fuzzy and NMPC on this same plant.
5. After that: metrics, robustness sweep, animation and video, README results.

## Files
- `matlab/`: parameters, dynamics, energy, validation
- `simulink/`: the model, its build script and its test
- `docs/derivation.md`: equations of motion
- `results/`: figures
