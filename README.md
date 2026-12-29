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
| [3D model](results/simscape_swingup.mp4) | LQR swing-up with the CAD shapes, from the Simscape model |
| [MuJoCo](results/mujoco_swingup.mp4) | All four in a separate physics engine, using the draft C controllers |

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
| MuJoCo simulation | Matches the MATLAB arm, and all four controllers work in it. To be repeated with the final C code |
| 3D model in Simscape Multibody | Done, matches the equations |
| Stress check of link 1 | Done, about 1/21 of the yield strength |
| C code | Being written, see section 9 of `OUTLINE.md`. The tuned constants are in [`docs/CONTROLLER_CONSTANTS.md`](docs/CONTROLLER_CONSTANTS.md), not final yet |
| Web demo | Done, [try it in your browser](https://honwesley.github.io/honwesley-portfolio/projects/pendubot.html). Code in `web/` |
| Poster and slides | Drafts in `poster/` and `slides/`, waiting for the last results |
| Reinforcement learning controller | Done in ideal conditions, realistic tests next |
| [Report](report/REPORT.pdf) | Covers the finished parts. The remaining results get added as they're done |
| Controller tuning | Tuned gains found, not tested in MATLAB yet |
| Final check and version 1.0 | Planned |
| Launch video, then publishing it | Last steps |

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
rerun_all               % every test and video again, about 3 hours

validate_plant          % plant checks
check_swingup           % swing-up without Simulink
check_random_starts     % 20 random starts
check_lqr               % LQR design, balance and pulse tests
check_controllers       % LQR, PID and fuzzy side by side
check_nmpc              % NMPC against LQR, takes a few minutes
compare_controllers     % all four on the same tests, takes several minutes
compare_tuned           % default and tuned gains on the same tests, 15 to 20 minutes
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

**Being rerun:** the model now has elbow friction and a gentler swing-up. The numbers, figures and videos below are from before that change, with no elbow friction.

Simulation only, with the solid-bar masses. Everything is from MATLAB R2026b except the MuJoCo table and the finite element stresses, which come from Python.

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

**More realistic conditions.** The same 150 starts, now with sensor noise (0.1 deg), 8000-count encoders, speeds estimated by a Kalman filter, a motor model on 24 V, torque arriving 2 ms late and 1 mN·m of dry friction at each joint. These values are assumed or come from example datasheets.

| | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|
| Balanced, ideal | 72 of 100 | 75 of 100 | 72 of 100 | 80 of 100 |
| Balanced, realistic | 68 of 100 | 73 of 100 | 70 of 100 | 79 of 100 |
| Swing-ups, ideal | 50 of 50 | 50 of 50 | 50 of 50 | 49 of 50 |
| Swing-ups, realistic | 50 of 50 | 50 of 50 | 50 of 50 | 50 of 50 |

All four hold up well, but the motor works harder. In the 5 deg test, RMS torque rises from about 0.09 N·m to between 0.22 and 0.33 N·m.

![Ideal and realistic results side by side](results/comparison_real.png)

**Sensors and motor**, tested separately:

- **Angle noise:** with speeds from a simple filter, all four controllers pass every run with up to 0.1 deg of noise. A Kalman filter raises that to 0.2 deg.
- **Encoders:** with the Kalman filter, all four pass every run at 8000 counts per turn. At 1024 counts only one run fails, an LQR balance start.
- **Motor:** all 320 runs with the example motor work, and the voltage stays under 9 V of the 24 V available.

The Kalman filter knows the exact arm and torque here, so these are best-case numbers.

![Noise test](results/noise_seeds.png)

**Late torque and dry friction**, each tested alone with perfect sensors:

- **Late torque:** from a 5 deg start, LQR and NMPC settle within 2 deg with up to 9 ms of delay, PID and fuzzy with up to 8 ms. Past that the arm wobbles, and it falls by 25 ms.
- **Dry friction:** with 3 mN·m at both joints, no controller settles within 2 deg, though most runs stay up and wobble. The elbow causes this, because no motor acts there.

![Torque delay](results/delay.png)

![Dry friction](results/friction.png)

**Wrong parameters.** The controllers keep the assumed values while the real arm's masses, lengths, inertias and friction all differ, for 100 different arms per row. Swing-ups that worked:

| Largest change | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|
| ±5% | 99 of 100 | 96 of 100 | 99 of 100 | 99 of 100 |
| ±10% | 97 of 100 | 93 of 100 | 98 of 100 | 97 of 100 |
| ±20% | 93 of 100 | 91 of 100 | 85 of 100 | 90 of 100 |
| ±30% | 83 of 100 | 81 of 100 | 65 of 100 | 72 of 100 |

Balancing from 5 deg is much easier and works for at least 98 of 100 arms even at ±30%. Changed one at a time, the length of link 1 matters most overall.

![Wrong parameters](results/wrong_params.png)

**Recovery map.** Which starting angles each controller can save, from rest, out of 441 on a grid of ±40 deg on link 1 and ±60 deg on link 2:

| LQR | PID | Fuzzy | NMPC |
|---|---|---|---|
| 43.8% | 46.0% | 43.3% | 50.6% |

![Recovery map](results/recovery_map.png)

**A fifth controller that learned by trial and error.** One small neural network swings the arm up and balances it, with no equations and no switching rule. It trained in MuJoCo, then ran in MATLAB on the same tests as the other four. Training was repeated with three random seeds, and all three are shown:

| | Seed 1 | Seed 2 | Seed 3 | Best of the other four |
|---|---|---|---|---|
| Balanced, starts near upright | 100 of 100 | 100 of 100 | 100 of 100 | 80 of 100, NMPC |
| Median time | 0.82 s | 0.83 s | 0.82 s | 1.05 s, NMPC |
| Swing-ups that worked | 50 of 50 | 50 of 50 | 50 of 50 | 50 of 50, LQR, PID and fuzzy |
| Median time | 0.93 s | 0.94 s | 0.99 s | 2.32 s, LQR |
| 5 deg start on link 1 | 0.51 s | 0.57 s | 0.40 s | 0.87 s, LQR and NMPC |
| Push on link 2, after it ends | 0.40 s | 0.41 s | 0.28 s | 0.75 s, LQR and NMPC |

![Learned controller against the other four](results/rl_comparison.png)

Keep these limits in mind:

- **Ideal conditions only.** The noise, delay and friction tests come next.
- **It has a head start on this test.** It trained on random starts from the same or slightly wider ranges, though never on the test starts. The other four were not tuned for these starts.
- **It is less precise.** It settles 0.02 to 0.05 deg from upright. LQR gets within 0.00001 deg.
- It updates the torque every 10 ms. LQR, PID and fuzzy update every 1 ms.

See [`rl/README.md`](rl/README.md) for the training setup.

**The same arm in MuJoCo.** MuJoCo is a separate physics engine that works out the motion from the bodies and joints. Its accelerations match the MATLAB equations in all 1000 random test cases. The four controllers then ran in it, using the draft C code. Time to get back within 2 deg:

| Test | | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|---|
| Swing-up from hanging | MuJoCo | 2.28 s | 5.39 s | 1.32 s | 2.01 s |
| | MATLAB | 2.28 s | 5.39 s | 1.32 s | 2.01 s |
| Push on link 2, after it ends | MuJoCo | 0.75 s | 2.04 s | 0.77 s | 0.75 s |
| | MATLAB | 0.75 s | 2.04 s | 0.77 s | 0.75 s |

The MuJoCo times come from a run on a cloud computer with MuJoCo 4.2.0. They match because both use the same assumed masses, friction and torque limit, so this checks the equations and the code, not a real arm.

**3D model in Simscape Multibody.** A second model that works out the motion from the bodies and joints, with the shapes from the CAD draft and the same assumed masses. In a 2 s fall, its angles stay within 5.0e-7 rad of the equations. The LQR swing-up gets within 2 deg at 2.28 s in both.

![Simscape against the equations](results/simscape_swingup.png)

**Stress in link 1.** The largest loads come from a fall with the motor off, not from the swing-up: 67.5 N at the elbow, against 17.4 N at most in a swing-up. With all the peak loads at once, the highest stress is 11.3 MPa, at a screw hole. That is about 1/21 of the 240 MPa yield strength of 6061-T6 aluminum. The loads come from MATLAB and the stress from a finite element run in Python. Impacts, fatigue and screw contact are not included.

![Stress in link 1](results/link_fea.png)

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
| `web/` | Browser version of the simulation, checked against the MATLAB numbers |
| `firmware/` | Unfinished [draft of the controllers in C](firmware/README.md) |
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
