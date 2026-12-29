# Pendubot

MATLAB and Simulink simulation of a Pendubot, a two-link arm with a motor at the shoulder and a free elbow. The arm swings up from hanging and balances upright. The goal is to compare PID, LQR, NMPC and fuzzy control on the same plant. This is a simulation and modeling project, with no hardware.

![Swing-up in Simulink](results/swingup_simulink.png)

## Videos

Each controller swings the arm up, balances it, then takes a push on link 2.

| Video | What it shows |
|---|---|
| [All four side by side](results/final_compare.mp4) | The same run for every controller |
| [30 deg lean](results/final_lean30.mp4) | NMPC recovers, the others fall. Half speed |
| [LQR](results/final_lqr.mp4), [PID](results/final_pid.mp4), [fuzzy](results/final_fuzzy.mp4), [NMPC](results/final_nmpc.mp4) | One controller each, with angle and torque plots |
| [3D model](results/simscape_swingup.mp4) | LQR swing-up with the CAD shapes, from the Simscape model |
| [MuJoCo](results/mujoco_swingup.mp4) | All four in a separate physics engine, using the C controllers |

All videos are simulations with assumed masses, friction and torque limit.

## Status

| Part | Status |
|---|---|
| Equations of motion, plant, validation | Done |
| Simulink plant | Done |
| Swing-up with LQR balance | Done |
| LQR balance and disturbance tests | Done |
| PID and fuzzy | Done |
| NMPC | Done |
| Draft CAD model | Done. Its shapes are used in the 3D model, its masses are not used in the main results |
| Comparison over many starts | Done |
| Added-mass test | Done |
| MATLAB app | Done, gives the same results as the scripts |
| Automatic tests | Done. The quick checks run [on GitHub](https://github.com/honwesley/pendubot/actions/workflows/tests.yml) when the code changes |
| Controller schematic and PCB | Done, see [`pcb/`](pcb/README.md). Designed and rule-checked, not built or tested |
| Realistic simulation: sensor noise, encoders, motor, delay, dry friction, all at once, wrong parameters, recovery map | Done |
| MuJoCo simulation | Matches the MATLAB arm, and all four controllers work in it. |
| 3D model in Simscape Multibody | Done, matches the equations |
| Stress check of link 1 | Done, about 1/30 of the yield strength |
| C code | Done: written and checked, also on an emulated microcontroller. NMPC is too slow for the chip's 1 ms step. The tuned constants are in [`docs/CONTROLLER_CONSTANTS.md`](docs/CONTROLLER_CONSTANTS.md), final since 2026-12-29 |
| Web demo | [Try it in your browser](https://honwesley.github.io/honwesley-portfolio/projects/pendubot.html). The version with the new friction and swing-up is ready in `web/`. The live page may still show the older model |
| Poster and slides | Done: [poster](poster/Pendubot_poster.pdf) and [slides](slides/Pendubot_slides.pdf) |
| Reinforcement learning controller | Done, in ideal and realistic conditions |
| [Report](report/REPORT.pdf) | Written, with all results. A final read-through is left |
| Controller tuning | Done, see the tuned gains in the results |
| Final check and version 1.0 | Check done: 23 of 23 scripts passed from a fresh download, in MATLAB on the same Mac. The version 1.0 tag is left |
| Launch video | Done, 15 seconds. It goes on the portfolio next, the last step |

## Assumptions

Nothing here was measured, so the results describe this model, not a real machine.

| Value | Used here | Where it comes from |
|---|---|---|
| Mass of each link | 0.2433 kg | Placeholder: solid aluminum bar, 11 x 2 x 1/4 in |
| Center of mass | 0.1397 m from the joint | Placeholder: middle of the bar |
| Inertia of each link | 0.001583 kg·m² | Placeholder: solid bar |
| Motor torque limit | 3 N·m | Assumption |
| Friction | 0.002 N·m·s/rad at the shoulder, 0.0014 at the elbow | Assumption. The elbow number is from a paper on a different, real Pendubot, which gives no units |

The draft CAD model in `cad/` gives heavier estimates, which `params.m` does not use. See [the CAD notes](cad/CAD_NOTES.md).

## Run it

Needs MATLAB, Simulink and Control System Toolbox. Built in R2026b.

```matlab
cd matlab
quick_check             % start here: does everything work on this computer?
pendubot_app            % app with sliders: pick a controller and settings, press Run
run_all_checks          % the quick checks in one go
make_videos             % all the final videos
rerun_all               % every test and video again, a little over 2 hours

validate_plant          % plant checks
check_swingup           % swing-up without Simulink
check_random_starts     % 20 random starts
check_lqr               % LQR design, balance and pulse tests
check_controllers       % LQR, PID and fuzzy side by side
check_nmpc              % NMPC against LQR, takes a few minutes
compare_controllers     % all four on the same tests, takes several minutes
compare_tuned           % default and tuned gains on the same tests, about 35 minutes
check_added_mass        % unknown mass on the arm, takes 5 to 10 minutes

check_noise_seeds       % sensor noise, 10 minutes or more
check_encoder_limit     % coarser and coarser encoders
check_motor_seeds       % motor model, 10 minutes or more
run_section8            % delay, friction, all effects at once, recovery map, wrong parameters: 1 to 2 hours

cd ../simulink
test_simulink_plant     % Simulink plant against ode45
test_closed_loop        % Simulink swing-up
test_lqr_simulink       % Simulink balance and pulse tests
test_controllers_simulink   % LQR, PID and fuzzy in Simulink
test_nmpc_simulink          % NMPC in Simulink
open_system('pendubot_closed_loop')

build_simscape_model        % 3D model, needs Simscape Multibody
test_simscape               % 3D model against the equations
simscape_video              % 3D swing-up video

cd ../rl
compare_rl                  % learned controller on the same tests, takes a few minutes
```

Run `init_pendubot` before opening a model by hand.

The MuJoCo checks need Python and a C compiler, not MATLAB. The full steps are in [`mujoco/README.md`](mujoco/README.md). In short, from the repo folder:

```bash
python3 -m venv .venv
source .venv/bin/activate              # run this line again in every new terminal
pip install mujoco numpy
gcc -O2 -shared -fPIC -DPB_DOUBLE -Ifirmware/src firmware/src/pendubot_control.c -lm -o mujoco/libpendubot.so
python mujoco/check_plant.py         # the arm against MATLAB
python mujoco/check_lqr.py           # LQR balance
python mujoco/run_controllers.py     # all four swing-ups
python mujoco/check_disturbance.py   # all four push tests

pip install pillow imageio imageio-ffmpeg
python mujoco/record_video.py        # the MuJoCo video
```

## Results

The model has had elbow friction and a gentler swing-up since 2026-12-29. Everything below uses them.

Simulation only, with the solid-bar masses. Everything is from MATLAB R2026b except the MuJoCo table and the finite element stresses, which come from Python.

| Check | Result |
|---|---|
| Energy drift over 10 s, no friction or torque | 1.43e-10 J |
| Simulink vs `ode45`, 2 s fall | 1.29e-07 rad |
| Swing-up from hanging, both links stay within 2 deg | From 2.27 s |
| Swing-up from 20 random starts near hanging | 20 of 20 balanced, median 2.03 s, slowest 2.54 s |
| Peak motor torque | 3 N·m, at the limit |

**LQR**, with `Q = diag([10 40 1 1])` and `R = 2`:

| Test | Back within 2 deg | Peak, link 1 / link 2 | Peak torque |
|---|---|---|---|
| 5 deg start on link 1 | 0.88 s | 10.68 / 12.96 deg | 2.64 N·m |
| 0.05 N·m push on link 2 for 0.1 s | 0.76 s after it ends | 7.19 / 10.57 deg | 0.27 N·m |

LQR recovers from a lean of up to 24 deg on link 1. The Simulink and plain MATLAB runs agree to within 0.02 deg.

![LQR in Simulink](results/lqr_simulink.png)

**All four controllers** on the same tests, time to get back within 2 deg:

| Test | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|
| 5 deg start on link 1 | 0.88 s | 2.47 s | 0.92 s | 0.88 s |
| Push on link 2, after it ends | 0.76 s | 2.04 s | 0.79 s | 0.77 s |
| Swing-up from hanging, one run | 2.27 s | 5.32 s | 1.88 s | 1.41 s |

One swing-up run is not a fair ranking, because the time depends on when the arm happens to come close to upright. So each controller also ran from the same 100 starts near upright and 50 starts near hanging:

| | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|
| Balanced, starts near upright | 67 of 100 | 70 of 100 | 68 of 100 | 76 of 100 |
| Median time | 1.04 s | 3.14 s | 1.04 s | 1.07 s |
| Swing-ups that worked | 50 of 50 | 50 of 50 | 50 of 50 | 50 of 50 |
| Median time | 2.12 s | 5.34 s | 1.84 s | 1.44 s |

Times only count the starts that worked. Starts near upright are within 30 deg on each joint and 1 rad/s.

![Share of starts balanced over time](results/comparison_starts.png)

![Which starts near upright worked](results/comparison_region.png)

- **NMPC** recovers from the most starts, about as fast as LQR, and swings up fastest.
- **PID** balances slightly more starts than LQR but takes about three times as long.
- **Fuzzy** is very close to LQR. The fuzzy controller uses the LQR gains to build its inputs.

![Push test: LQR, PID and fuzzy](results/controllers_pulse.png)

**Tuned gains.** The gains above came mostly from the web demo or were a first choice. Each controller was then tuned by a computer search, to settle as fast as possible, and run on the same tests. Default to tuned:

| | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|
| Balanced, starts near upright, of 100 | 67 to 66 | 70 to 66 | 68 to 66 | 76 to 85 |
| Median time | 1.04 to 0.87 s | 3.14 to 0.81 s | 1.04 to 0.94 s | 1.07 to 0.99 s |
| 50 swing-ups near hanging, median time | 2.12 to 1.56 s | 5.34 to 1.46 s | 1.84 to 1.46 s | 1.44 to 1.00 s |
| Slowest of those 50 | 2.67 to 6.39 s | 5.65 to 3.76 s | 2.66 to 4.66 s | 1.85 to 1.62 s |
| Most turns of link 2 in those 50 | 1.2 to 9.4 | 1.1 to 5.0 | 2.0 to 6.9 | 0.6 to 1.3 |
| Swing-ups from 100 fast random starts, median time | 2.51 to 1.71 s | 5.21 to 1.75 s | 2.49 to 1.66 s | 2.01 to 1.18 s |
| Swing-ups with the arm up to 30% different, of 50 | 43 to 47 | 45 to 48 | 36 to 46 | 46 to 46 |
| Still up with torque 20 ms late, of 50 balance starts | 23 to 23 | 36 to 32 | 23 to 21 | 32 to 18 |

Every swing-up worked with both sets in the hanging and fast-start tests. A typical swing-up is now faster with all four, and PID gains the most. That has costs:

- The slowest swing-up near hanging takes longer for LQR and fuzzy.
- Link 2 can spin more near hanging, up to 9.4 turns with LQR instead of 1.2.
- PID balances 4 starts fewer, fuzzy 2 and LQR 1.
- NMPC copes much worse with late torque.

The gains were picked on other starts, not on the 150 test starts. An earlier tuned set had already been run on those, though.

![Default and tuned gains](results/tuned.png)

**Added mass the controllers don't know about.** A weight goes on the tip of link 2, which is 0.243 kg by itself. Starts near upright that worked:

| Added mass | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|
| 0 kg | 33 of 50 | 34 of 50 | 33 of 50 | 38 of 50 |
| 0.05 kg | 28 of 50 | 31 of 50 | 28 of 50 | 32 of 50 |
| 0.1 kg | 26 of 50 | 29 of 50 | 26 of 50 | 31 of 50 |
| 0.2 kg | 22 of 50 | 26 of 50 | 22 of 50 | 23 of 50 |
| 0.4 kg | 16 of 50 | 22 of 50 | 16 of 50 | 16 of 50 |

NMPC loses its lead as the mass grows, because it plans with the wrong model. PID holds on best. Swing-up works in at least 17 of 20 runs with 0.05 kg. With 0.2 kg it mostly fails: 6, 1, 4 and 1 of 20 for LQR, PID, fuzzy and NMPC. That is the cost of the gentler swing-up. The older one managed 5 to 12 of 20 there.

![Added-mass results](results/added_mass.png)

**More realistic conditions.** The same 150 starts, now with sensor noise (0.1 deg), 8000-count encoders, speeds estimated by a Kalman filter, a motor model on 24 V, torque arriving 2 ms late and 1 mN·m of dry friction at each joint. These values are assumed or come from example datasheets.

| | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|
| Balanced, ideal | 67 of 100 | 70 of 100 | 68 of 100 | 76 of 100 |
| Balanced, realistic | 66 of 100 | 70 of 100 | 66 of 100 | 71 of 100 |
| Swing-ups, ideal | 50 of 50 | 50 of 50 | 50 of 50 | 50 of 50 |
| Swing-ups, realistic | 50 of 50 | 50 of 50 | 49 of 50 | 50 of 50 |

All four hold up well, but the motor works harder. In the 5 deg test, RMS torque rises from about 0.09 N·m to between 0.22 and 0.34 N·m.

![Ideal and realistic results side by side](results/comparison_real.png)

**Sensors and motor**, tested separately:

- **Angle noise:** with speeds from a simple filter, all four controllers pass every run with up to 0.1 deg of noise. A Kalman filter raises that to 0.2 deg.
- **Encoders:** with the Kalman filter, all four pass every run at 8000 counts per turn. At 1024 counts only one run fails, an LQR swing-up.
- **Motor:** all 320 runs with the example motor work, and the voltage stays under 7.5 V of the 24 V available.

The Kalman filter knows the exact arm and torque here, so these are best-case numbers.

![Noise test](results/noise_seeds.png)

**Late torque and dry friction**, each tested alone with perfect sensors:

- **Late torque:** from a 5 deg start, LQR and NMPC settle within 2 deg with up to 9 ms of delay, PID and fuzzy with up to 8 ms. Past that the arm wobbles, and it falls by 25 ms.
- **Dry friction:** with 3 mN·m at both joints, no controller settles within 2 deg, but nearly every arm that balanced without it stays up and wobbles. The elbow causes this, because no motor acts there.

![Torque delay](results/delay.png)

![Dry friction](results/friction.png)

**Wrong parameters.** The controllers keep the assumed values while the real arm's masses, lengths, inertias and friction all differ, for 100 different arms per row. Swing-ups that worked:

| Largest change | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|
| ±5% | 100 of 100 | 95 of 100 | 99 of 100 | 100 of 100 |
| ±10% | 97 of 100 | 90 of 100 | 97 of 100 | 100 of 100 |
| ±20% | 92 of 100 | 89 of 100 | 83 of 100 | 99 of 100 |
| ±30% | 87 of 100 | 88 of 100 | 76 of 100 | 91 of 100 |

Balancing from 5 deg is much easier and works for at least 98 of 100 arms even at ±30%. Changed one at a time, the length of link 1 matters most overall.

![Wrong parameters](results/wrong_params.png)

**Recovery map.** Which starting angles each controller can save, from rest, out of 441 on a grid of ±40 deg on link 1 and ±60 deg on link 2:

| LQR | PID | Fuzzy | NMPC |
|---|---|---|---|
| 40.6% | 43.3% | 41.0% | 45.6% |

![Recovery map](results/recovery_map.png)

**A fifth controller that learned by trial and error.** One small neural network swings the arm up and balances it, with no equations and no switching rule. It trained in MuJoCo, then ran in MATLAB on the same tests as the other four. Training was repeated with three random seeds, and all three are shown:

| | Seed 1 | Seed 2 | Seed 3 | Best of the other four, default gains |
|---|---|---|---|---|
| Balanced, starts near upright | 100 of 100 | 100 of 100 | 100 of 100 | 76 of 100, NMPC |
| Median time | 0.93 s | 0.96 s | 0.91 s | 1.04 s, LQR and fuzzy |
| Swing-ups that worked | 50 of 50 | 50 of 50 | 50 of 50 | 50 of 50, all four |
| Median time | 0.97 s | 0.99 s | 1.00 s | 1.44 s, NMPC |
| 5 deg start on link 1 | 0.49 s | 0.57 s | 0.40 s | 0.88 s, LQR and NMPC |
| Push on link 2, after it ends | 0.39 s | 0.40 s | 0.27 s | 0.76 s, LQR |

![Learned controller against the other four](results/rl_comparison.png)

In the realistic tests, with the same settings as the other four:

| | Seed 1 | Seed 2 | Seed 3 | The other four |
|---|---|---|---|---|
| All effects at once, starts near upright, of 100 | 100 | 100 | 100 | 66 to 71 |
| All effects at once, swing-ups, of 50 | 50 | 50 | 50 | 49 to 50 |
| Starting angles saved in the recovery map, of 441 | 441 | 441 | 441 | 179 to 201 |
| Latest torque that still stays up | 18 ms | 16 ms | 16 ms | 22 to 24 ms |
| Balances an arm up to 30% different, of 100 | 85 | 79 | 85 | 98 to 100 |

It is best at big disturbances and with everything at once. It is worse than the others with late torque, when balancing a very different arm, and with speeds from a simple filter, where it never settles within 2 deg.

![Learned controller in realistic conditions](results/rl_section8.png)

Keep these limits in mind:

- **It was trained without elbow friction** and not trained again after the friction was added.
- **It has a head start on this test.** It trained on random starts from the same or slightly wider ranges, though never on the test starts. The other four use their default gains here.
- **It is less precise.** It settles 0.02 to 0.05 deg from upright. LQR gets within 0.00001 deg.
- It updates the torque every 10 ms. LQR, PID and fuzzy update every 1 ms.

See [`rl/README.md`](rl/README.md) for the training setup.

**The same arm in MuJoCo.** MuJoCo is a separate physics engine that works out the motion from the bodies and joints. Its accelerations match the MATLAB equations in all 1000 random test cases. The four controllers then ran in it, using the C code. Time to get back within 2 deg:

| Test | | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|---|
| Swing-up from hanging | MuJoCo | 2.27 s | 5.32 s | 1.88 s | 1.41 s |
| | MATLAB | 2.27 s | 5.32 s | 1.88 s | 1.41 s |
| Push on link 2, after it ends | MuJoCo | 0.76 s | 2.04 s | 0.79 s | 0.77 s |
| | MATLAB | 0.76 s | 2.04 s | 0.79 s | 0.77 s |

The MuJoCo times come from a run on a cloud computer with MuJoCo 4.2.0. They match because both use the same assumed masses, friction and torque limit, so this checks the equations and the code, not a real arm.

**The same swing-up in every version.** MATLAB, Simulink, Simscape, MuJoCo and the C code in double precision give the same times to the millisecond, for all four controllers. The C code in single precision, as on the chip, is within 0.006 s of MATLAB from the same rounded start. This checks the code against itself, not against a real arm.

![Swing-ups in every version](results/versions.png)

**Controllers in C.** The C code in single precision, as on the chip, passed all six tests in MATLAB. Largest torque difference from MATLAB, and time to swing up from hanging:

| | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|
| Torque, random states | 2.3e-6 N·m | 3.6e-6 N·m | 4.0e-6 N·m | 0.014 N·m |
| Swing-up, C | 2.261 s | 5.315 s | 1.873 s | 1.397 s |

- All 240 swing-ups from random starts near hanging balanced.
- **NMPC has a looser limit:** 97% of states within 0.03 N·m. Near some states, a tiny change makes its optimizer pick a different plan, in double precision too. In a cloud test of 20,000 states, 0.6% were over, by up to 1.8 N·m.
- **The chip needs a faster look-ahead, which has a cost.** The slowest random start goes from 2.54 to 6.92 s for LQR and from 5.58 to 8.11 s for PID. Fuzzy settles 0.16 s sooner from hanging, so its test limit is 0.2 s instead of 0.05 s.
- **On an emulated chip** (cloud run, Renode 1.16.1), 42 of 42 torques sent over serial matched within 0.0037 N·m. With a 1 kHz timer, 36 of 36 matched within 7.2e-7 N·m, for LQR, PID and fuzzy. Nothing has run on a real chip.

**3D model in Simscape Multibody.** A second model that works out the motion from the bodies and joints, with the shapes from the CAD draft and the same assumed masses. In a 2 s fall, its angles stay within 1.1e-6 rad of the equations. The LQR swing-up gets within 2 deg at 2.27 s in both.

![Simscape against the equations](results/simscape_swingup.png)

**Stress in link 1.** The largest loads come from a fall with the motor off, not from the swing-up: 47.7 N at the elbow, against 23.8 N at most in a swing-up. With all the peak loads at once, the highest stress is 8.1 MPa, at a screw hole. That is about 1/30 of the 240 MPa yield strength of 6061-T6 aluminum. The loads come from MATLAB and the stress from a finite element run in Python. Impacts, fatigue and screw contact are not included.

![Stress in link 1](results/link_fea.png)

**NMPC against LQR from larger leans.** For small leans they behave almost the same. NMPC recovers from larger ones, because it plans around the torque limit:

| Lean on link 1 | LQR | NMPC |
|---|---|---|
| 20 deg | 1.15 s | 1.16 s |
| 25 deg | Fails | 1.15 s |
| 28 deg | Fails | 1.10 s |
| 30 deg | Fails | 0.96 s |
| 32 deg | Fails | Fails |
| 36 deg | Fails | Fails |

"Fails" means it did not settle in 2.5 s.

![LQR and NMPC from a 30 deg lean](results/nmpc_vs_lqr.png)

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
| `web/` | Browser version of the simulation, checked against the MATLAB numbers |
| `firmware/` | [The controllers in C](firmware/README.md) and their tests |
| `rl/` | Learned controller: training, networks and [setup](rl/README.md) |
| `mujoco/` | The arm in MuJoCo, with its checks and [setup steps](mujoco/README.md) |
| `drafts/` | Old drafts, out of date |
| `versions/` | The same swing-up in every version of the model, and a check that runs everything from a fresh download |
| `poster/`, `slides/` | Poster and slides as PDF |
| `video/` | Launch video files and [script](video/SCRIPT.md) |
| `report/` | Written report of the findings, [PDF](report/REPORT.pdf) |
| `docs/derivation.md` | Equations of motion and linear model |
| `OUTLINE.md` | Short to-do list |
| `HANDOFF.md` | Full detail for continuing the work with an LLM |
