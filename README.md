# Pendubot

MATLAB and Simulink simulation of a Pendubot, a two-link arm with a motor at the shoulder and a free elbow. The arm swings up from hanging and balances upright. The goal is to compare PID, LQR, NMPC and fuzzy control on the same plant. This is a simulation and modeling project, with no hardware.

![Swing-up in Simulink](results/swingup_simulink.png)

## Videos

Each controller swings the arm up, balances it, then takes a push on link 2.

| Video | What it shows |
|---|---|
| [All four side by side](results/final_compare.mp4) | The same run for every controller |
| [32 deg lean](results/final_lean32.mp4) | NMPC recovers, the others fall. Half speed |
| [LQR](results/final_lqr.mp4), [PID](results/final_pid.mp4), [fuzzy](results/final_fuzzy.mp4), [NMPC](results/final_nmpc.mp4) | One controller each, with angle and torque plots |

## Status

| Part | Status |
|---|---|
| Equations of motion, plant, validation | Done |
| Simulink plant | Done |
| Swing-up with LQR balance | Done |
| LQR balance and disturbance tests | Done |
| PID and fuzzy | Done |
| NMPC | Done |
| Draft CAD model | Done, not used in the simulation |
| Comparison over many starts | Done |
| Added-mass test | Done |
| MATLAB app | Done, gives the same results as the scripts |
| Controller schematic and PCB | Done, see [`pcb/`](pcb/README.md). Designed and rule-checked, not built or tested |
| Sensors, motor, C code, 3D model, MuJoCo, automatic tests and more | Next, see sections 8 to 13 of `OUTLINE.md` |
| Reinforcement learning controller, web demo, poster and slides | Planned, see sections 14 to 16 of `OUTLINE.md` |
| [Report](report/REPORT.pdf) | Covers the finished parts. The remaining results get added as they're done |
| Final check and version 1.0 | Planned |
| Launch video | Last step |

## Assumptions

Nothing here was measured, so the results describe this model, not a real machine.

| Value | Used here | Where it comes from |
|---|---|---|
| Mass of each link | 0.2433 kg | Placeholder: solid aluminum bar, 11 x 2 x 1/4 in |
| Center of mass | 0.1397 m from the joint | Placeholder: middle of the bar |
| Inertia of each link | 0.001583 kg·m² | Placeholder: solid bar |
| Motor torque limit | 3 N·m | Assumption |
| Friction | 0.002 N·m·s/rad at the shoulder, none at the elbow | Assumption |

The draft CAD model in `cad/` gives heavier estimates, which `params.m` does not use. See [the CAD notes](cad/CAD_NOTES.md).

## Run it

Needs MATLAB, Simulink and Control System Toolbox. Built in R2026b.

```matlab
cd matlab
quick_check             % start here: does everything work on this computer?
pendubot_app            % app with sliders: pick a controller and settings, press Run
run_all_checks          % the quick checks in one go
make_videos             % all the final videos

validate_plant          % plant checks
check_swingup           % swing-up without Simulink
check_random_starts     % 20 random starts
check_lqr               % LQR design, balance and pulse tests
check_controllers       % LQR, PID and fuzzy side by side
check_nmpc              % NMPC against LQR, takes a few minutes
compare_controllers     % all four on the same tests, takes several minutes
check_added_mass        % unknown mass on the arm, takes 5 to 10 minutes

cd ../simulink
test_simulink_plant     % Simulink plant against ode45
test_closed_loop        % Simulink swing-up
test_lqr_simulink       % Simulink balance and pulse tests
test_controllers_simulink   % LQR, PID and fuzzy in Simulink
test_nmpc_simulink          % NMPC in Simulink
open_system('pendubot_closed_loop')
```

Run `init_pendubot` before opening a model by hand.

## Results

Simulation only, from MATLAB R2026b with the solid-bar masses.

| Check | Result |
|---|---|
| Energy drift over 10 s, no friction or torque | 1.43e-10 J |
| Simulink vs `ode45`, 2 s fall | 3.98e-06 rad |
| Swing-up from hanging, both links stay within 2 deg | From 2.28 s |
| Swing-up from 20 random starts near hanging | 20 of 20 balanced, median 2.35 s, slowest 4.69 s |
| Peak motor torque | 3 N·m, at the limit |

**LQR**, with `Q = diag([10 40 1 1])` and `R = 2`:

| Test | Back within 2 deg | Peak, link 1 / link 2 | Peak torque |
|---|---|---|---|
| 5 deg start on link 1 | 0.87 s | 10.40 / 12.55 deg | 2.56 N·m |
| 0.05 N·m push on link 2 for 0.1 s | 0.75 s after it ends | 6.95 / 10.23 deg | 0.27 N·m |

LQR recovers from a lean of up to 25 deg on link 1. The Simulink and plain MATLAB runs agree to within 0.02 deg.

![LQR in Simulink](results/lqr_simulink.png)

**All four controllers** on the same tests, time to get back within 2 deg:

| Test | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|
| 5 deg start on link 1 | 0.87 s | 2.53 s | 0.91 s | 0.87 s |
| Push on link 2, after it ends | 0.75 s | 2.04 s | 0.77 s | 0.75 s |
| Swing-up from hanging, one run | 2.28 s | 5.39 s | 1.32 s | 2.01 s |

One swing-up run is not a fair ranking, because the time depends on when the arm happens to come close to upright. So each controller also ran from the same 100 starts near upright and 50 starts near hanging:

| | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|
| Balanced, starts near upright | 72 of 100 | 75 of 100 | 72 of 100 | 80 of 100 |
| Median time | 1.06 s | 3.30 s | 1.08 s | 1.05 s |
| Swing-ups that worked | 50 of 50 | 50 of 50 | 50 of 50 | 49 of 50 |
| Median time | 2.32 s | 5.06 s | 2.70 s | 2.53 s |

Times only count the starts that worked. Starts near upright are within 30 deg on each joint and 1 rad/s.

![Share of starts balanced over time](results/comparison_starts.png)

![Which starts near upright worked](results/comparison_region.png)

- **NMPC** recovers from the most starts, as fast as LQR.
- **PID** balances slightly more starts than LQR but takes about three times as long.
- **Fuzzy** is very close to LQR. The fuzzy controller uses the LQR gains to build its inputs.

![Push test: LQR, PID and fuzzy](results/controllers_pulse.png)

**Added mass the controllers don't know about.** A weight goes on the tip of link 2, which is 0.243 kg by itself. Starts near upright that worked:

| Added mass | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|
| 0 kg | 35 of 50 | 36 of 50 | 35 of 50 | 39 of 50 |
| 0.05 kg | 30 of 50 | 32 of 50 | 29 of 50 | 35 of 50 |
| 0.1 kg | 26 of 50 | 30 of 50 | 26 of 50 | 29 of 50 |
| 0.2 kg | 22 of 50 | 26 of 50 | 22 of 50 | 25 of 50 |
| 0.4 kg | 16 of 50 | 22 of 50 | 16 of 50 | 16 of 50 |

NMPC loses its lead as the mass grows, because it plans with the wrong model. PID holds on best. Swing-up works in at least 17 of 20 runs up to 0.1 kg, then becomes unreliable.

![Added-mass results](results/added_mass.png)

**NMPC against LQR from larger leans.** For small leans they behave almost the same. NMPC recovers from larger ones, because it plans around the torque limit:

| Lean on link 1 | LQR | NMPC |
|---|---|---|
| 20 deg | 1.19 s | 1.15 s |
| 25 deg | 1.31 s | 1.04 s |
| 28 deg | Falls | 1.08 s |
| 32 deg | Falls | 0.85 s |
| 36 deg | Falls | Did not settle in 2.5 s |

![LQR falls from 32 deg, NMPC balances](results/nmpc_vs_lqr.png)

In balance-only tests, the arm counts as fallen once link 1 passes 90 deg, and the motor switches off.

NMPC took 1.3 ms per solve on a Mac (median), with a new plan every 10 ms. The worst solve ranged from 6.2 to 46.6 ms between runs. The simulation waits for each solve, so this does not affect the motion.

![Closed-loop Simulink model](results/simulink_closed_loop.png)

## Angles

- `q1` is link 1's angle from vertically up. `q2` is link 2's angle relative to link 1.
- Positive rotates clockwise, from up toward +x.
- `x = [q1; q2; q1dot; q2dot]`. Upright is all zeros, hanging is `q1 = pi`.

## Files

| Path | Contents |
|---|---|
| `matlab/` | Parameters, dynamics, controllers, checks, animation |
| `simulink/` | Models, build scripts, tests |
| `results/` | Figures and videos |
| `cad/` | Draft CAD model, STEP files and [notes](cad/CAD_NOTES.md) |
| `pcb/` | Controller schematic and board in KiCad, parts list and [pin map](pcb/PIN_MAP.md) |
| `firmware/` | Unfinished [draft of the controllers in C](firmware/README.md) |
| `drafts/` | Unfinished [stress check and 3D model notes](drafts/simscape_and_stress/README.md) |
| `report/` | Written report of the findings, [PDF](report/REPORT.pdf) |
| `docs/derivation.md` | Equations of motion and linear model |
| `OUTLINE.md` | Short to-do list |
| `HANDOFF.md` | Full detail for continuing the work with an LLM |
