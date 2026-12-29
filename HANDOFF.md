# Pendubot handoff for an LLM

You are helping Joyce, Wesley's project partner (the user), finish a Pendubot simulation in MATLAB and Simulink. This file is your full context. The user follows `OUTLINE.md`, which uses the same section numbers, and may just say "start at 9.1".

## Project
- **System:** a two-link arm. A motor drives joint 1 (shoulder). Joint 2 (elbow) is a free pin with no motor.
- **Goal:** swing up from hanging, balance upright, and compare PID, LQR, NMPC, fuzzy control and a learned controller on the same plant. It ends with a recorded simulation video for a portfolio.
- **Scope:** simulation and modeling only. Nothing will be built, bought or measured, so do not suggest hardware steps.
- **Modeled arm:** two 6061-T6 links, each 11 x 2 x 1/4 in, direct drive. A draft CAD model is in `cad/`.
- **Repo:** https://github.com/honwesley/pendubot

## Rules for you
1. Do one numbered step at a time: goal, exact code, what to run, expected result. Then stop and wait for the user to paste the output.
2. Never invent results or parameters. If something is missing, ask or mark it TODO. Label assumptions as assumptions.
3. Do not change the convention in 1.2. Repeat it at the top of every new file.
4. Reuse the existing functions. Keep a single copy of the equations, in `pendubot_dynamics.m`.
5. Read the existing files before changing them. If you can't open the repo, ask the user to paste the files a step needs.
6. The user runs all git commands. Give them as copy-paste blocks and always use `git add .`.
7. Save figures in `results/`.
8. After every finished step, update `README.md`, `OUTLINE.md` and this file. Only put numbers in the README that the user got in MATLAB.
9. If a test fails, fix it before moving on. Do not loosen a pass limit to make it pass.

## Existing code

| File | What it does |
|---|---|
| `matlab/params.m` | `p = params()`: all parameters, SI units |
| `matlab/pendubot_dynamics.m` | `xdot = pendubot_dynamics(x, tau, p, taud)`: `taud = [d1; d2]` is optional, torque is not limited here |
| `matlab/pendubot_energy.m` | `E = pendubot_energy(x, p)`: `x` is 4-by-N |
| `matlab/validate_plant.m` | Plant checks, 6 PASS lines |
| `matlab/pendubot_linearize.m` | `[A, B] = pendubot_linearize(p)`: about upright |
| `matlab/controller_params.m` | `c = controller_params(p)`: `kind`, gains `K`, `P`, `Q`, `R`, `pid`, `fuzzyScale`, `nmpc`, swing-up gains, `Vcatch`, `Vlose`, `Tpredict` |
| `matlab/swingup_control.m` | `tau = swingup_control(x, p, c)` |
| `matlab/hybrid_controller.m` | `[tau, mode, mem] = hybrid_controller(x, mode, p, c, mem)`: mode 0 swing-up, 1 balance, `mem` is controller memory, torque limited |
| `matlab/can_balance.m` | `ok = can_balance(z, p, c)`: simulates the chosen controller 0.4 s ahead to decide if it would hold |
| `matlab/balance_torque.m` | `[tau, mem] = balance_torque(z, mem, p, c)`: LQR, PID, fuzzy or NMPC, chosen by `c.kind`. `mem` is `c.nMem`-by-1 |
| `matlab/nmpc_solve.m`, `matlab/nmpc_predict.m` | NMPC optimizer and its fast prediction model |
| `matlab/check_nmpc.m` | NMPC against LQR, 4 PASS lines, start-angle table, solve time, 1 figure |
| `matlab/fuzzy_torque.m` | `tau = fuzzy_torque(z, c)`: 25-rule controller |
| `matlab/run_case.m` | `r = run_case(kind, x0, T, d2, p, pt, c, useSwing)`: one closed-loop run. In balance-only runs the motor switches off once link 1 passes 90 deg, and `r.tFall` is that time |
| `matlab/compare_controllers.m` | Section 6.1 and 6.2: all four on the standard tests and on many starts, 2 figures, 2 CSV tables |
| `matlab/check_controllers.m` | LQR, PID and fuzzy on three tests, 9 PASS lines, 3 figures |
| `matlab/check_swingup.m` | Swing-up from hanging without Simulink |
| `matlab/check_random_starts.m` | Swing-up from 20 random starts |
| `matlab/run_lqr.m` | `r = run_lqr(x0, T, d2, K, p)`: balance-only LQR run |
| `matlab/run_metrics.m` | `m = run_metrics(r, tPulseEnd)`: settling, recovery, peaks, torque |
| `matlab/check_lqr.m` | Section 4 checks, Q and R comparison, 2 figures |
| `matlab/add_tip_mass.m` | `pt = add_tip_mass(p, m)`: plant with a mass on the tip of link 2 |
| `matlab/check_added_mass.m` | Section 6.3: all four with a mass they don't know about, 1 PASS line, 1 figure, 1 CSV table |
| `matlab/run_case_real.m` | Section 8: `run_case.m` plus noise, encoders, speed estimators, motor model, delay and dry friction |
| `matlab/ekf_*.m`, `matlab/motor_*.m` | Section 8: Kalman filter and motor model used by `run_case_real.m` |
| `matlab/check_noise_seeds.m` | Section 8.1: several noise levels, 10 noise patterns each |
| `matlab/check_encoder_limit.m`, `matlab/check_motor_seeds.m` | Section 8.2: coarsest usable encoder, and the motor model |
| `matlab/plot_noise_encoder.m` | Sections 8.1 and 8.2: redraws `noise_seeds.png` and `encoder_limit.png` from the saved results |
| `matlab/check_ekf.m`, `check_encoder_resolution.m`, `check_motor_dynamics.m`, `check_noise_sweep.m`, `check_real_baseline.m`, `check_real_scenarios.m`, `check_sensor_noise.m`, `check_velocity_estimation.m` | Joyce's earlier tests for 8.1 and 8.2, mostly single runs. The tests above replace their results |
| `versions/check_versions.m`, `versions/run_mujoco.py` | Section 18.2: the same swing-up in every version |
| `versions/check_fresh_download.m` | Section 18.3: downloads the repo again and runs its main scripts |
| `matlab/check_delay.m`, `matlab/check_friction.m` | Section 8.3: 2 PASS lines each, figures and CSV tables |
| `matlab/compare_controllers_real.m` | Section 8.4: the 6.1 comparison with every effect on |
| `matlab/check_wrong_params.m`, `matlab/vary_params.m`, `matlab/plot_wrong_params.m` | Section 8.5: the test, the changed arms, and the figure |
| `matlab/recovery_map.m` | Section 8.6: which starting angles each controller can save |
| `matlab/run_section8.m`, `matlab/count_real_starts.m` | Run 8.3 to 8.6 in a row, and count the starts that worked |
| `matlab/rerun_all.m` | Runs every MATLAB and Simulink test again after a change to the model or gains, a little over 2 hours |
| `matlab/run_section11.m` | Section 11: runs `link_loads`, `build_simscape_model` and `test_simscape` |
| `simulink/build_simscape_model.m`, `simulink/pendubot_simscape.slx` | Section 11.1: the script and the 3D model it builds |
| `simulink/test_simscape.m`, `simulink/simscape_video.m` | Section 11.1: 7 checks against the equations, and the video |
| `cad/export_simscape.py`, `cad/step/simscape/` | Section 11.1: exports the CAD shapes for the 3D model |
| `matlab/link_loads.m`, `matlab/joint_forces.m`, `matlab/params_cad.m` | Section 11.2: loads on link 1 and the hand calculation |
| `cad/link_fea.py` | Section 11.2: finite element run in Python |
| `matlab/export_mujoco_reference.m` | Section 13.2: saves the MATLAB data for the MuJoCo checks in `mujoco/reference/` |
| `mujoco/README.md` | Section 13: setup, build and run steps |
| `mujoco/pendubot.xml`, `mujoco/view_model.py` | Section 13.1: the MuJoCo arm and a viewer |
| `mujoco/check_plant.py`, `mujoco/check_lqr.py` | Sections 13.2 and 13.3: the arm against MATLAB, and LQR balance in Python |
| `mujoco/run_controllers.py`, `mujoco/check_disturbance.py` | Section 13.3: all four controllers, swing-up and push test, using the C code |
| `mujoco/record_video.py` | Section 13.4: records `results/mujoco_swingup.mp4` |
| `rl/README.md` | Section 14: training setup, reward and commands |
| `rl/plant.py`, `rl/pendubot_env.py`, `rl/train.py` | Section 14: the arm for training, the learning environment and the training script |
| `rl/networks/`, `rl/runs/` | Section 14: the trained networks as CSV files, and the settings and training curves |
| `rl/compare_rl.m`, `rl/run_case_rl.m`, `rl/rl_torque.m`, `rl/load_network.m` | Section 14.3: the networks on the 6.1 tests, in MATLAB |
| `matlab/controller_params_tuned.m` | Section 18.1: the tuned gains for each controller |
| `matlab/compare_tuned.m` | Section 18.1: default and tuned gains on the same tests |
| `matlab/export_tuned_gains.m` | Section 18.1: writes the tuned gains as four C headers in `firmware/tuned/` |
| `firmware/matlab/check_section9.m` | Section 9.1: writes the gains to C, builds it and runs all six computer tests |
| `docs/CONTROLLER_CONSTANTS.md` | Sections 9 and 18.1: every controller constant for the C code |
| `matlab/animate_pendubot.m` | `animate_pendubot(t, X, tau, p, 'name', events)`: plays a run and saves an MP4. `events` adds captions and is optional |
| `matlab/animate_compare.m` | `animate_compare(runs, names, p, 'name', speed, events)`: several runs side by side |
| `matlab/make_videos.m` | Section 7.1: all six final videos, 4 PASS lines |
| `matlab/quick_check.m` | Section 1.3: one-minute check on a new computer, 10 PASS lines |
| `matlab/run_all_checks.m` | Section 12.1: runs the quick checks, stops with an error if one fails |
| `matlab/pendubot_app.m`, `matlab/check_app.m` | Section 12.2: the app with sliders, and its check, 8 PASS lines |
| `simulink/init_pendubot.m` | Sets paths, `p`, `c`, `x0`, `tau_test`, `d2` |
| `simulink/build_plant_model.m` | Builds `pendubot_plant.slx` from code |
| `simulink/test_simulink_plant.m` | Simulink checks, 3 PASS lines |
| `simulink/build_closed_loop_model.m` | Builds `pendubot_closed_loop.slx` |
| `simulink/test_closed_loop.m` | Closed-loop checks, 4 PASS lines |
| `simulink/test_controllers_simulink.m` | LQR, PID and fuzzy in Simulink, 9 PASS lines |
| `simulink/test_nmpc_simulink.m` | NMPC in Simulink, 3 PASS lines |
| `simulink/test_lqr_simulink.m` | LQR balance and pulse tests in Simulink, 2 PASS lines |
| `simulink/sfun_pendubot_*.m` | Level-2 MATLAB S-functions that call the `matlab/` files, no C compiler needed |
| `docs/derivation.md` | Equations of motion |
| `report/REPORT.pdf`, `.md`, `.tex` | Written report of the findings |
| `cad/` | Draft CAD model, see `cad/CAD_NOTES.md`. Not used by the simulation |

`p` has `l1 l2 m1 m2 r1 r2 I1 I2 g b1 b2 tauMax Ts massSource`, start states `x0_hang x0_upright x0_balance`, and derived constants `a d h p s Etop`.

`pendubot_plant.slx`: `tau_cmd` (constant `tau_test`) goes through `Torque limit` into the `Plant` subsystem, along with `Disturbance`. `Plant` outputs `x` and `E` to `Scopes` and to the logs `x_log`, `tau_log` and `E_log`. The solver is ode4 with a fixed 1 ms step.

## Physics and parameters

Solve `M(q)*qdd + C(q,qd)*qd + G(q) + F*qd = [tau; 0] + taud`. Constants:
```text
a = I1 + m1*r1^2 + m2*l1^2     d = I2 + m2*r2^2     h = m2*l1*r2
p = (m1*r1 + m2*l1)*g          s = m2*r2*g          Etop = p + s

M  = [a+d+2h*cos(q2), d+h*cos(q2); d+h*cos(q2), d]
w1 = tau + d1 + h*sin(q2)*(2*q1d*q2d + q2d^2) + p*sin(q1) + s*sin(q1+q2) - b1*q1d
w2 =       d2 - h*sin(q2)*q1d^2               +             s*sin(q1+q2) - b2*q2d
[q1dd; q2dd] = M \ [w1; w2]

Kinetic   T = 0.5*(a+d+2h*cos(q2))*q1d^2 + (d+h*cos(q2))*q1d*q2d + 0.5*d*q2d^2
Potential V = p*cos(q1) + s*cos(q1+q2)      (zero at motor shaft height)
```

| Parameter | Value now | Source |
|---|---|---|
| `l1`, `l2` | 0.2794 m | 11 in design length |
| `m1`, `m2` | 0.2433 kg | Assumption, solid bar at 2700 kg/m³ |
| `r1`, `r2` | 0.1397 m | Assumption, half length |
| `I1`, `I2` | 0.001583 kg·m² | Assumption, `m*l^2/12` |
| `g` | 9.81 m/s² | Standard |
| `b1`, `b2` | 0.002, 0.0014 N·m·s/rad | Assumptions: portfolio demo, and a paper on a different Pendubot |
| `tauMax` | 3 N·m | Assumption, portfolio demo |
| `Ts` | 0.001 s | Design choice, 1 kHz control |

Results already confirmed in Wesley's MATLAB and Simulink R2026b:

| Check | Result |
|---|---|
| Energy drift, 10 s, no friction or torque | 1.43e-10 J |
| Work balance error, 5 s | 4.41e-12 J |
| 0.01 rad from hanging | Stays within 0.01 rad |
| 0.01 rad from upright | Falls, 5.47 rad peak |
| Simulink vs `ode45`, 2 s fall | 3.98e-06 rad difference |
| Torque limit | Asked for 10, applied 3 N·m |

## Where things stand

| Part | Status |
|---|---|
| Parameters, dynamics, energy, validation | Done, passed in Wesley's MATLAB R2026b |
| Simulink plant | Done, passed in Wesley's Simulink |
| 3 Swing-up, switching rule, closed-loop Simulink model | Done, passed in Wesley's MATLAB and Simulink |
| 4 LQR tests | Done, passed in Wesley's MATLAB and Simulink |
| 5.0 to 5.2 PID and fuzzy | Done, passed in Wesley's MATLAB and Simulink |
| 5.3 NMPC | Done, passed in Wesley's MATLAB and Simulink |
| 6.1 and 6.2 Comparison | Done in Wesley's MATLAB |
| 6.3 Added-mass sweep | Done in Wesley's MATLAB |
| 7.1 Final videos | Done. All six `final_*.mp4` files are in `results/`, made in Wesley's MATLAB |
| 7.2 README | Done. Keep it updated after every step |
| 8 Realistic simulation | Done in Wesley's MATLAB |
| 9 Embedded code | Done by Joyce, and repeated with the new constants on 2026-12-29. NMPC is still too slow for the chip's 1 ms step |
| 10 Electronics | Wesley's part. Done: designed and rule-checked, not built or tested |
| 11 3D model and stress | Wesley's part. Done. The model and loads ran in Wesley's MATLAB, the finite elements in Python |
| 12 Tools | Wesley's part. Done: the checks run on GitHub, and the app matches the scripts |
| 13 MuJoCo simulation | Done, run in the cloud. Joyce did 13.1 to 13.3, Wesley did 13.4. Repeated on 2026-12-29 with the new model and gains |
| 14 Reinforcement learning controller | Wesley's part. Done, in ideal and realistic conditions, in Wesley's MATLAB |
| 15 Web demo | Wesley's part. Done: live on the portfolio site |
| 16 Poster and slides | Wesley's part. Drafts have the results so far. 9 and 14 are still missing |
| 17 Report | Wesley's part. In `report/`, covers sections 2 to 8 and 10 to 14.3. The remaining results still have to be added |
| 18 Final check and release | Wesley's part. 18.1 to 18.3 are done in Wesley's MATLAB. 18.4 is left |
| 19 Launch video | Wesley's part. Script draft in `video/SCRIPT.md`. Made after 18 |
| 20 Publish | Wesley's part. Not started. Always the last step |

**New default model.** On 2026-12-29 Wesley made elbow friction (`b2` = 0.0014 N·m·s/rad, assumed) and a gentler swing-up the default, because link 2 could spin more than 20 turns before. The values are in `params.m` and `controller_params.m`.
- The new swing-up gains are `kp` 4, `kd` 1.6, `ke` 4.6, `kx` 3 and `kick` 8. They were 6, 4, 80, 8 and 8.
- **All MATLAB and Simulink results are redone** with `rerun_all`, which took 135 minutes on Wesley's Mac. Commit `c03003b` has the old model and its results.
- **Still old:** the live web demo, and numbers marked reference or older model.
- **The cost:** swing-up copes worse with an unknown heavy weight on the tip, see 6.3.
- **In normal swing-ups** from near hanging, link 2 turns at most about 2 times. From fast random starts it can still spin up to 19 times.
- **To rerun everything:** `rerun_all` in the `matlab` folder. It carries on if a part fails, and skips finished parts if started again. Don't edit code in `matlab/`, `simulink/` or `rl/` while it runs. Check `results/rerun_status.csv` before using any number, because a failed part can leave old files behind.
- **One part always says CHECK:** `export_video_motions`, because one realistic fuzzy swing-up of 50 fails, so 199 of 200 work. That is a real result, not an error.

Every number below marked **reference** came from Octave or Python or C++ copies of the same equations. Use them to check the user's results. Never present them as MATLAB results or publish them.

---

## 1. Set up

### 1.1 Clone and check toolboxes
```bash
git clone https://github.com/honwesley/pendubot.git
cd pendubot
```
In MATLAB run `ver`. You need Simulink and Control System Toolbox. The fuzzy and NMPC controllers are plain MATLAB and need no extra toolbox. The model was saved in R2026b, so an older release may not open it. In that case run `build_plant_model(true)`, which rebuilds it from code and replaces any hand edits.

After each finished step:
```bash
git pull
git add .
git commit -m "Say what you did"
git push
```
The user needs collaborator access to push. If it is refused, they should ask Wesley.

### 1.2 Learn the convention
- `q1`: link 1 angle from vertically **up**. `q2`: link 2 angle **relative** to link 1.
- Positive rotates from up toward +x (clockwise).
- `x = [q1; q2; q1dot; q2dot]`. Upright is all zeros, hanging is `q1 = pi`.
- Motor torque `tau` acts on joint 1 only.
- Use SI units and radians in code. Use degrees only in plots.
- Put the convention at the top of every new file. Ignore the angles in portfolio Figure 2, which use a different convention.

The equations are in `docs/derivation.md`. They were checked with a symbolic solver.

### 1.3 Rerun existing tests
```matlab
cd matlab
quick_check               % 10 PASS lines, about a minute
```
It checks the plant, all four controllers on a 5 deg start and a swing-up, and the saved Simulink model. Each settling time is compared with the one from Wesley's MATLAB. It does not overwrite any figures or results.

- `SKIP Simulink is not installed` means 9 checks instead of 10.
- If only the Simulink line fails on a release older than R2026b, run `build_plant_model(true)` and `build_closed_loop_model(true)` in the `simulink` folder.
- If a swing-up time is off but the 5 deg starts match, the motion may just have drifted. Swing-up is very sensitive to rounding. Run `check_random_starts` before looking for a bug.

**Done when:** all lines say PASS on the user's computer.

To check the rest too, these are the other scripts and how many PASS lines each should print:

| Script | PASS lines |
|---|---|
| `matlab/validate_plant.m` | 6 |
| `simulink/test_simulink_plant.m` | 3 |
| `matlab/check_swingup.m` | 1 |
| `matlab/compare_controllers.m` | None, it prints tables |
| `matlab/check_random_starts.m` | 1 |
| `matlab/check_lqr.m` | 5 |
| `matlab/check_controllers.m` | 9 |
| `matlab/check_nmpc.m` | 4 |
| `matlab/check_added_mass.m` | 1, then a table |
| `matlab/compare_tuned.m` | None, it prints tables |
| `simulink/test_closed_loop.m` | 4 |
| `simulink/test_lqr_simulink.m` | 2 |
| `simulink/test_controllers_simulink.m` | 9 |
| `simulink/test_nmpc_simulink.m` | 3 |
| `matlab/check_delay.m` | 2, then tables |
| `matlab/check_friction.m` | 2, then tables |
| `matlab/check_wrong_params.m` | 2, then tables |
| `simulink/test_simscape.m` | 7, needs Simscape Multibody. Run `build_simscape_model` first |
| `rl/compare_rl.m` | None, it prints tables |

---

## 2. Parameters

### 2.1 Masses
**Done.** The model uses solid-bar estimates for mass, center of mass and inertia. They are assumptions, and nothing will be measured. Say so wherever results are shown.

### 2.2 Torque limit and friction
**Done.** `p.tauMax = 3` and `p.b1 = 0.002` are assumptions from the portfolio demo. `p.b2 = 0.0014`, the elbow friction, is an assumption too. The number is the one identified for a different, real Pendubot in a UCSC hybrid control paper, which gives no units. It was 0 before 2026-12-29. Keep them all labeled that way.

### 2.3 Optional: draft CAD masses
The draft CAD in `cad/` includes guessed hubs, encoders and fasteners, so it is heavier. `params.m` does not use these numbers. Only switch if the user asks, because every result in this file and the README would have to be redone.

| | Mass | Center of mass | Inertia about its own center of mass |
|---|---|---|---|
| Link 1 group | 0.5765 kg | 0.1467 m | 0.008302 kg·m² |
| Link 2 group | 0.3449 kg | 0.1051 m | 0.003331 kg·m² |

These come from `cad/CAD_NOTES.md`, so check there for the latest values. They are estimates too. To switch (`matlab/params_cad.m` already has these numbers, and section 11 uses it):
1. Set `m1`, `m2`, `r1`, `r2`, `I1` and `I2` in `matlab/params.m`, and say so in `p.massSource`.
2. Retune PID as in 5.1. LQR, fuzzy and NMPC gains update by themselves.
3. Rerun every script in 1.3 and sections 3 to 6. The arm needs more torque, so the 3 N·m limit will matter more.

---

## 3. Swing-up and balance

### 3.1 Run the MATLAB version
```matlab
cd matlab
check_swingup
```
- `swingup_control.m` picks a link 1 acceleration that pushes the energy toward its upright value, then computes the torque for it.
- `controller_params.m` holds every gain. The LQR gain is recomputed from `params.m`.
- `hybrid_controller.m` switches between the two using `V = z'*P*z`, a measure of distance from upright. It starts balancing when `V` is below `Vcatch = 40` **and** `can_balance.m` predicts that LQR will hold. It gives up above `Vlose = 120`.

**Confirmed in Wesley's MATLAB:** from hanging, both links stay within 2 deg from 2.27 s, with 1 mode switch and torque hitting the 3 N·m limit.

### 3.2 Build it in Simulink
These files are in `simulink/`. All four checks passed in Wesley's Simulink with the current switching rule: upright to 6.64e-10 deg, inside 2 deg from 2.27 s, 1 mode switch, and an exact match with plain MATLAB over the first second.

- `sfun_pendubot_controller.m`: Level-2 S-function at 1 kHz. Input `x`, output `[tau; mode]`, parameters `p, c`. It stores `mode` and the controller memory in a Dwork and calls `hybrid_controller.m`.
- `build_closed_loop_model.m`: copies `pendubot_plant.slx` to `pendubot_closed_loop.slx`, replaces the constant torque with the controller, logs `mode_log`, and adds the joint 2 pulse. The pulse size is `d2`, on from 1.0 s to 1.1 s.
- `test_closed_loop.m`: 4 checks and 2 figures.

```matlab
build_closed_loop_model      % add (true) to rebuild, which replaces hand edits
test_closed_loop
```
If the script fails, the user can wire the same thing by hand: Plant `x` to Controller, Controller to a 2-output Demux, output 1 to `Torque limit`, output 2 to the scope and `mode_log`.

**Done when:** Simulink reaches and holds upright, with timing close to `check_swingup`. Swing-up is very sensitive, so small differences are normal.

### 3.3 Tune the switching
The first version switched to balance whenever `V < 40`. That was often too early, so balancing failed and it had to try again. The hanging test took 13 mode switches. For example, a 26 deg start on link 1 has `V = 39`, but LQR cannot recover from it with 3 N·m.

The fix is `can_balance.m`. When `V` drops below `Vcatch`, it simulates LQR 0.4 s ahead with the torque limit. It only switches if `V` stays below `Vlose` and ends lower than it started.

```matlab
cd matlab
check_swingup            % 2.27 s and 1 switch
check_random_starts      % 20 of 20 balanced
cd ../simulink
test_closed_loop         % 4 PASS lines
```

**Confirmed in Wesley's MATLAB:** 20 of 20 random starts balanced, median 2.03 s, slowest 2.54 s, 1.0 switches on average. When the rule was added, on the older model without elbow friction, the hanging test went from 3.82 s and 13 switches to 2.28 s and 1 switch.

**Reference, older model** (no elbow friction, old swing-up gains), 400 random starts near hanging (link 1 within 17 deg, small speeds), 12 s each, from a separate Python copy of the model:

| Rule | Settled in time | Median time inside 2 deg | Slowest 10% take over | Average switches |
|---|---|---|---|---|
| `Vcatch = 5` | 376 of 400 | 4.11 s | 9.70 s | 1.7 |
| `Vcatch = 10` | 378 of 400 | 4.35 s | 9.59 s | 2.4 |
| `Vcatch = 20` | 379 of 400 | 4.25 s | 9.11 s | 7.5 |
| `Vcatch = 40`, first version | 400 of 400 | 2.14 s | 3.81 s | 8.5 |
| `Vcatch = 40` with prediction, **current** | 400 of 400 | 2.29 s | 4.32 s | 1.2 |

It also settled 400 of 400 starts at any angle, with speeds up to 5 and 10 rad/s, averaging 1.2 switches. The cost is slightly slower catches in exchange for far fewer failed ones.

- Swing-up also depends on the model being right. Section 6.3 tests it with the wrong masses.
- The prediction takes 200 model steps. It only runs in swing-up mode when the arm is near upright. The simulation waits for it, so the time does not matter here.

**Done.**

---

## 4. LQR

All of section 4 runs from two scripts:
```matlab
cd matlab
check_lqr                % 5 PASS lines, a Q and R table, 2 figures
cd ../simulink
test_lqr_simulink        % 2 PASS lines, 1 figure
```

### 4.1 Check the linear model
`check_lqr` compares the linear model with a numerical derivative of the full model, then checks controllability and stability.

**Confirmed in Wesley's MATLAB:** they match to 2.63e-10, and the controllability matrix has rank 4.

| | Real parts of eigenvalues |
|---|---|
| Open loop | -14.191, -5.088, 5.053, 13.034 |
| With LQR | -172.786, -6.030, -6.030, -3.853 |

Two positive open-loop values mean the arm falls on its own. All LQR values are negative, so it is stable near upright.

### 4.2 Choose Q and R
Current values are `Q = diag([10 40 1 1])` and `R = 2`, from the portfolio demo. They give `K = [-30.296 -26.197 -6.680 -3.503]`, with `tau = -K*z`.

**Confirmed in Wesley's MATLAB** with `check_lqr`:

| Choice | Q diagonal | R | 5 deg settling | Pulse peak, link 2 | RMS torque | Largest start that recovers |
|---|---|---|---|---|---|---|
| **Current** | 10, 40, 1, 1 | 2 | 0.88 s | 10.57 deg | 0.091 N·m | 24 deg |
| Less torque | 10, 40, 1, 1 | 8 | 0.88 s | 11.18 deg | 0.079 N·m | 23 deg |
| More torque | 10, 40, 1, 1 | 0.5 | 0.88 s | 10.25 deg | 0.104 N·m | 24 deg |
| Tighter angles | 40, 160, 1, 1 | 2 | 0.70 s | 10.77 deg | 0.113 N·m | 19 deg |
| More damping | 10, 40, 4, 4 | 2 | 1.25 s | 10.26 deg | 0.098 N·m | 27 deg |

**Recommendation:** keep the current values. They sit in the middle. Tighter angles settle faster but recover from smaller starts, and more damping does the opposite. Changing `Q` or `R` also changes `P`, so `Vcatch` and the swing-up checks would need repeating.

### 4.3 Balance and disturbance tests
- **Balance:** start 5 deg off on link 1.
- **Pulse:** start upright, then 0.05 N·m on joint 2 from 1.0 s to 1.1 s. In Simulink, set `d2 = 0.05`.
- `test_lqr_simulink` repeats both in Simulink and compares with plain MATLAB.

**Confirmed in Wesley's MATLAB and Simulink.** Simulink differs from plain MATLAB by 0 deg on the 5 deg start and 0.0156 deg on the pulse:

| Test | Settling or recovery | Peak, link 1 / link 2 | Peak torque | RMS torque, 5 s |
|---|---|---|---|---|
| 5 deg start | 0.88 s | 10.68 / 12.96 deg | 2.64 N·m | 0.091 N·m |
| Pulse | 0.76 s after it ends | 7.19 / 10.57 deg | 0.27 N·m | 0.059 N·m |

**Done.**

---

## 5. Other controllers

### 5.0 Shared setup
Swing-up, capture, wrapped angles and torque limit are the same for every controller. Only the balance torque changes. This is all in the repo:

- `c.kind` picks `'lqr'`, `'pid'`, `'fuzzy'` or `'nmpc'`. The default is `'lqr'`.
- `balance_torque.m` computes the torque. `hybrid_controller.m` and `can_balance.m` both use it.
- The capture check must predict with the same controller that will balance. When it used LQR for everyone, fuzzy was caught in states it could not hold and never settled in the hanging test.
- The Simulink controller block reads `c.kind` from the workspace. The model does not need rebuilding.

```matlab
cd matlab
check_controllers            % 9 PASS lines, 3 figures
cd ../simulink
test_controllers_simulink    % 9 PASS lines
```
To run one controller in Simulink by hand:
```matlab
init_pendubot
c.kind = 'pid';  x0 = p.x0_hang;
out = sim('pendubot_closed_loop', 'StopTime', '10');
```

**Confirmed in Wesley's MATLAB and Simulink.** All 18 checks passed, and Simulink differs from plain MATLAB by at most 0.0156 deg:

| Test | LQR | PID | Fuzzy |
|---|---|---|---|
| 5 deg start: settling time | 0.88 s | 2.47 s | 0.92 s |
| Pulse: recovery time | 0.76 s | 2.04 s | 0.79 s |
| Swing-up from hanging: settling time | 2.27 s | 5.32 s | 1.88 s |

**Done.**

### 5.1 PID
A PID on link 1 alone cannot hold up link 2. This one adds two loops into one torque: PID on link 1's angle, and PD on link 2's **absolute** angle. The gains are in `c.pid` and come from the portfolio demo.

- The signs look reversed for a normal PID. They are right for this plant, because pushing link 1 one way whips link 2 the other way.
- The integral is limited to ±0.5 rad·s and resets to 0 at each capture.
- It is slower than LQR because the integral decays slowly.
- **Retune if the masses change**, because these gains are fixed numbers. Start from the LQR gain: `kp2 = -K(2)`, `kd2 = -K(4)`, `kp1 = -0.8*(K(1)-K(2))` and `kd1 = -0.85*(K(3)-K(4))`. That gives the default values for the older model without elbow friction, which are still in use.
- Then check that every closed-loop eigenvalue has a negative real part, including the integral state.

### 5.2 Fuzzy
`fuzzy_torque.m` has 25 rules and needs no toolbox.

- Inputs are the LQR angle part and rate part, each scaled by `c.fuzzyScale` (30 N·m) and limited to ±1.
- Rule outputs, with rows for angle error and columns for rate error:

| | NB | NS | ZE | PS | PB |
|---|---|---|---|---|---|
| **NB** | NB | NB | NB | NS | ZE |
| **NS** | NB | NB | NS | ZE | PS |
| **ZE** | NB | NS | ZE | PS | PB |
| **PS** | NS | ZE | PS | PB | PB |
| **PB** | ZE | PS | PB | PB | PB |

**Important:** do not copy the portfolio demo's fuzzy controller. With evenly spaced triangles, product AND and evenly spaced outputs, the math reduces to exactly the LQR law near upright, so the comparison would mean nothing. This version uses min AND and moves the NS and PS peaks to ±0.4, which makes it a different, nonlinear controller. It still builds on the LQR gains, so say that in the write-up.

To tune it, change the peaks in `in`, the values in `out`, or `c.fuzzyScale`. To use Fuzzy Logic Toolbox instead, rebuild the same sets and rules with `mamfis`, `addMF` and `addRule`. It won't match exactly, because `mamfis` calculates its output differently, and `evalfis` is much slower.

### 5.3 NMPC
A solver written for this project, in plain MATLAB. It needs no extra toolbox and runs the same way in Simulink.

```matlab
cd matlab
check_nmpc               % 4 PASS lines, a start-angle table, solve times, 1 figure
cd ../simulink
test_nmpc_simulink       % 3 PASS lines
```

**How it works**
1. Every 10 ms it predicts 0.4 s ahead with the full nonlinear model and the torque limit.
2. The plan is 8 torque corrections `v`, one per 50 ms block. The applied torque is `limit(limit(-K*z) + v)`.
3. A Gauss-Newton optimizer changes `v` to lower the cost: the LQR weights `Q` and `R` along the way, and `z'*P*z` at the end.
4. Only the first correction is used, then it solves again, starting from the last plan.

The LQR part runs at 1 kHz between solves. It keeps the prediction stable, because one closed-loop eigenvalue sits near -173. The settings are in `c.nmpc`.

**What to expect.** For small motions, LQR is already the best answer for this cost, so NMPC gives almost the same result. The difference shows when the torque limit matters.

**Confirmed in Wesley's MATLAB and Simulink.** All 7 checks passed, and Simulink differs from plain MATLAB by at most 0.0157 deg:

| Test | LQR | NMPC |
|---|---|---|
| 5 deg start: settling time | 0.88 s | 0.88 s |
| Pulse: recovery time | 0.76 s | 0.77 s |
| Swing-up from hanging: settling time | 2.27 s | 1.41 s |
| 20 deg start: settling time | 1.15 s | 1.16 s |
| 25 deg start: settling time | Did not settle in 2.5 s | 1.15 s |
| 28 deg start: settling time | Did not settle in 2.5 s | 1.10 s |
| 30 deg start: settling time | Did not settle in 2.5 s | 0.96 s |
| 32 and 36 deg start | Did not settle in 2.5 s | Did not settle in 2.5 s |

**About the fall in the figure.** The first version of this test kept the motor on after the fall, so it spun the arm up to over 20 turns per second and the plot turned into stripes. `run_case.m` now switches the motor off once link 1 passes 90 deg, and the figure stops there. From 30 deg, LQR passes 90 deg at 0.13 s. The arm still tumbles afterwards, because it is already moving fast.

**Things to know**
- **Solve time** on Wesley's Mac was 1.3 ms median, with a new plan due every 10 ms. The worst solve was 46.6, 10.5 and 6.2 ms in three earlier runs, and 5.4 ms in the 2026-12-29 comparison. The simulation waits for each solve, so the motion is not affected.
- `nmpc_predict.m` has its own many-at-once copy of the dynamics for speed. `check_nmpc` compares it with `pendubot_dynamics.m`. Change both together.
- The capture check predicts with LQR for NMPC, because solving inside it would be far too slow.
- It is a local optimizer, so it can miss a better plan for large starts. In MATLAB it recovers from 20, 25, 28 and 30 deg, but not 32. Other leans were not tried with elbow friction, so do not claim it works everywhere up to 30 deg.
- Do not try 0.5 s with 5 blocks and 20 ms between solves. In early tests that failed from 28 deg.

**Done.**

---

## 6. Compare

### 6.1 Same tests for all four
```matlab
cd matlab
compare_controllers      % takes several minutes
```
It saves `comparison_standard.csv`, `comparison_starts.csv`, `comparison.mat`, `comparison_starts.png` and `comparison_region.png` in `results/`.

| Test | Starts | Disturbance | Length |
|---|---|---|---|
| Balance | 5 deg on link 1 | none | 5 s |
| Pulse | upright | 0.05 N·m on joint 2, 1.0 to 1.1 s | 5 s |
| Swing-up | hanging | none | 10 s |
| Many balance starts | 100, within 30 deg on each joint and 1 rad/s | none | 5 s |
| Many swing-up starts | 50, within 0.3 rad of hanging and 1 rad/s | none | 10 s |

- The starts come from a fixed formula that spreads them evenly, so every controller and every computer gets the same ones.
- A run counts as balanced if both angles stay within 2 deg for at least the last 0.5 s.
- One run on its own: `r = run_case('pid', p.x0_upright, 5, 0.05, p, p, c, false);`

**Confirmed in Wesley's MATLAB:**

| | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|
| Balance starts that worked | 67 of 100 | 70 of 100 | 68 of 100 | 76 of 100 |
| Median / slowest time | 1.04 / 1.31 s | 3.14 / 4.27 s | 1.04 / 1.24 s | 1.07 / 1.72 s |
| Swing-ups that worked | 50 of 50 | 50 of 50 | 50 of 50 | 50 of 50 |
| Median / slowest time | 2.12 / 2.67 s | 5.34 / 5.65 s | 1.84 / 2.66 s | 1.44 / 1.85 s |

Every swing-up switches to balance once and stays there.

**The 90 deg cutoff changes the NMPC result.** In the C++ copy without it, on the older model without elbow friction, NMPC balanced 99 of 100 starts, because it could swing the arm down and around and still catch it within 5 s. The other three did not change. The cutoff is kept because this test is about balancing, not swinging up again. State it next to the result.

Times only include the starts that worked, so always show them with the success count.

### 6.2 Metrics
The 2 deg band is a choice. Keep it the same for everyone and state it.

| Metric | Definition |
|---|---|
| Settling time | Last time either angle is outside ±2 deg |
| Overshoot | Largest swing past upright, opposite the starting side |
| Steady-state error | Mean absolute angle over the last 1 s |
| Peak deflection | Largest absolute angle after the pulse starts |
| Recovery time | From pulse end until both angles stay within ±2 deg |
| Peak and RMS torque | Of the limited torque, over the full run |
| Compute cost | Median and worst time per controller call, from `tic`/`toc` |

If a run never settles, write "did not settle". Never leave out failed runs. Compute times depend on the computer, so say which one.

Use `matlab/run_metrics.m`, which is already in the repo.

Pass `tPulseEnd = 1.1` for the pulse test and 0 otherwise. Overshoot only makes sense for the 5 deg test.

**Confirmed in Wesley's MATLAB**, 5 s runs (10 s for swing-up):

| | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|
| 5 deg: settling time | 0.88 s | 2.47 s | 0.92 s | 0.88 s |
| 5 deg: peak, link 1 / link 2 | 10.68 / 12.96 deg | 11.10 / 13.30 deg | 10.60 / 12.75 deg | 10.70 / 12.98 deg |
| 5 deg: overshoot, link 1 | 0 deg | 3.07 deg | 0 deg | 0 deg |
| 5 deg: mean error in the last 1 s | 4.1e-06 deg | 0.47 deg | 1.7e-05 deg | 4.0e-06 deg |
| 5 deg: peak / RMS torque | 2.64 / 0.091 N·m | 2.49 / 0.092 N·m | 3.00 / 0.094 N·m | 2.42 / 0.088 N·m |
| Pulse: peak, link 1 / link 2 | 7.19 / 10.57 deg | 8.05 / 10.91 deg | 7.11 / 10.43 deg | 7.22 / 10.58 deg |
| Pulse: recovery time | 0.76 s | 2.04 s | 0.79 s | 0.77 s |
| Swing-up from hanging: settling time | 2.27 s | 5.32 s | 1.88 s | 1.41 s |
| Swing-up: RMS torque | 0.527 N·m | 0.516 N·m | 0.366 N·m | 0.318 N·m |

### 6.3 Added-mass sweep
A mass `m` goes on the tip of link 2, but the controllers keep the original `p`. The swing-up energy target, the capture check and the NMPC predictions are then all slightly wrong.

```matlab
cd matlab
check_added_mass         % 1 PASS line, then a table. Takes about 5 to 10 minutes
```
- `add_tip_mass(p, m)` makes the true plant `pt`. `run_case` takes `p` for the controller and `pt` for the plant.
- Tip masses are 0, 0.05, 0.1, 0.2 and 0.4 kg. Link 2 itself is 0.243 kg.
- Each controller gets the first 50 balance starts and 20 swing-up starts from the same formula as 6.1, plus the pulse test.
- A 5 deg start is too easy to separate the controllers. In Octave, LQR, PID and fuzzy all still pass it at 0.8 kg.
- To try it in Simulink, set `pt = add_tip_mass(p, 0.1)` and change the `Dynamics` and `Energy` block parameter from `p` to `pt`.

**Confirmed in Wesley's MATLAB**, starts near upright that worked:

| Added mass | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|
| 0 kg | 33 of 50 | 34 of 50 | 33 of 50 | 38 of 50 |
| 0.05 kg | 28 of 50 | 31 of 50 | 28 of 50 | 32 of 50 |
| 0.1 kg | 26 of 50 | 29 of 50 | 26 of 50 | 31 of 50 |
| 0.2 kg | 22 of 50 | 26 of 50 | 22 of 50 | 23 of 50 |
| 0.4 kg | 16 of 50 | 22 of 50 | 16 of 50 | 16 of 50 |

Swing-ups that worked, of 20, and the pulse test:

| Added mass | LQR | PID | Fuzzy | NMPC | Pulse recovery, LQR | Pulse peak on link 2, LQR |
|---|---|---|---|---|---|---|
| 0 kg | 20 | 20 | 20 | 20 | 0.76 s | 10.57 deg |
| 0.05 kg | 17 | 17 | 18 | 20 | 0.63 s | 7.68 deg |
| 0.1 kg | 20 | 19 | 17 | 12 | 0.52 s | 6.13 deg |
| 0.2 kg | 6 | 1 | 4 | 1 | 0.38 s | 4.54 deg |
| 0.4 kg | 1 | 0 | 0 | 0 | 0.21 s | 3.22 deg |

With 0.2 kg or more, swing-up mostly fails. The older, stronger swing-up did better there, with 5 to 12 of 20 at 0.2 kg.

**Why pulse recovery gets faster with more mass.** The push is the same 0.05 N·m, so it moves a heavier arm less. The arm has less to recover from. It does not mean the controllers handle a heavy arm better.

**Done.**

---

## 7. Publish

### 7.1 Final videos
```matlab
cd matlab
make_videos              % 4 PASS lines, 6 videos, several minutes
```
| File in `results/` | What it shows |
|---|---|
| `final_lqr.mp4`, `final_pid.mp4`, `final_fuzzy.mp4`, `final_nmpc.mp4` | Swing-up, balance, then a push on link 2 at 8 s |
| `final_compare.mp4` | The same four runs side by side |
| `final_lean30.mp4` | All four from a 30 deg lean, half speed. Only NMPC recovers |

- Each controller video joins two runs. The second starts from the exact state where the first ended, but the controller memory is reset at the join, at 7 s.
- Every video says on screen that the masses, friction and torque limit are assumed.
- Do not resize or cover the figure windows while it runs.
- MATLAB can only write MP4 files on Mac and Windows. On Linux, change `'MPEG-4'` to `'Motion JPEG AVI'` in both animation files.
- If a file is over 100 MB, GitHub refuses it, so shorten it.

For any other run:
```matlab
r = run_case('pid', p.x0_upright, 4, 0.05, p, p, c, false);     % push at 1 s
animate_pendubot(r.t, r.x, r.tau, p, 'pid_push')
```
These videos in `results/` are from the older model, so don't use them as current results: `final_lean32`, `lqr_lean`, `lqr_lean20`, `lqr_lean32`, `lqr_push`, `nmpc_lean32`, `nmpc_swingup` and `swingup_simulink`.

### 7.2 README results
**Done.** The README has the videos, the assumptions, how to run it, the block diagram, the comparison plots and the results tables. Every number is from Wesley's MATLAB with the solid-bar masses, which are labeled as placeholders. If anything is rerun with other values, redo all of it together.

---

## Before sections 8 to 13

**Who does what.** Joyce (the user) has finished section 9 and 13.1 to 13.3. Wesley does sections 16 to 20, and has finished 8, 10, 11, 12, 13.4, 14, 15 and 18.1. Do not work on Wesley's sections unless Joyce or Wesley asks for it. All of them are required.

Everything is done on a computer. Nothing gets built, bought or measured. Do one part at a time. Section 9 does not have to wait for Wesley's parts. Section 20, publishing, is always last, right after the launch video.

Some parts have early drafts or first numbers, noted under each part. Treat them as unfinished and check them again.

**Shared choices.** 8.2, 9.1 and 9.2 must match Wesley's board in section 10. Nothing was bought. These are examples chosen from datasheets:

| Item | Choice |
|---|---|
| Microcontroller | STM32F407VGT6, 8 MHz crystal |
| Motor | Anaheim Automation BLY343D-48V-1000 (sheet L010350), 3-phase brushless, 8 poles, no gearbox |
| Encoders, both joints | Omron E6B2-CWZ1X, 2000 P/R, 8000 counts per turn, incremental with an index pulse |
| Motor driver | TI DRV8323RS, set up over SPI, current-sense gain 20 |
| Supply | 24 V, a design choice, not the motor's 48 V rating |
| Current sensing | `V = 1.65 - 0.1*I`, in volts and amps, linear to about 14 A |
| Supply sensing | `V(PA1) = supply * 5.1/105.1` |

| Pins | Use |
|---|---|
| PA6, PA7, PC4 | Encoder 1, shoulder: A, B, index (TIM3) |
| PB6, PB7, PB5 | Encoder 2, elbow: A, B, index (TIM4) |
| PA8, PA9, PA10 and PB13, PB14, PB15 | Motor PWM, high and low side (TIM1). Needs dead time |
| PB12 | Emergency stop, low means stop (TIM1 break input) |
| PC8, PC9 | Driver enable (high is on), driver fault (low is fault) |
| PB10, PC2, PC3, PB11 | Driver SPI2: clock, MISO, MOSI, chip select |
| PA0, PC0, PC1 | Motor current A, B, C |
| PA1, PC5 | Supply voltage, board temperature |
| PD13, PD14, PD15 | Hall sensors A, B, C |
| PA2, PA3 | Serial port to the PC (USART2) |
| PA11, PA12, PD0 | USB, USB present |
| PA13, PA14, PB3 | Debug port, debug trace (SWO) |
| PB2 | BOOT1, held low |
| PA4, PA5, PB0 | Optional: temperatures of half bridges A, B, C (ADC1 inputs 4, 5, 8) |
| PB8, PB9, PD1 | Optional: INA238 supply monitor on I2C1, address 0x40, and its alert (low is alert) |
| PD2, PD3 | Optional, read only: hot-swap power good, brake resistor on |
| PC10, PC11, PC12 | Start button (low is pressed), two LEDs |

The schematic is finished, and `pcb/PIN_MAP.md` has the full pin table with timer names and conversions. If anything here differs from it, go by `pcb/PIN_MAP.md`.

Two things the chip's code must do:
- **After an emergency stop:** write every driver register again before restarting, because the stop also wipes the driver's settings.
- **At start:** zero the encoders with the arm hanging at rest, because they only count changes in angle.

**Rules for every part**
- If a step needs a toolbox or program the user does not have, say so before starting.
- Put new code in new files. Do not change `run_case.m`, `params.m` or the finished tests, so the existing results stay valid.
- Every new number is an assumption unless it comes from a datasheet. Name the source next to it.
- Say "designed and simulated, not built" wherever a result is shown.
- Update `README.md`, `OUTLINE.md` and this file when it's done.

---

## 8. Realistic simulation

**Wesley's part, done.** All of 8.1 to 8.6 ran in Wesley's MATLAB.

`matlab/run_case_real.m` is `run_case.m` with an extra `opt` input. With `opt` empty it gives exactly the same run.

| Field of `opt` | Meaning |
|---|---|
| `noiseStd` | Angle noise, standard deviation [rad] |
| `encoderCounts` or `encoderBits` | Encoder steps per turn |
| `estimator` | `'none'` for perfect speeds, `'filtered'` or `'ekf'` |
| `motorEnabled`, `motorKe` | Motor model from `motor_params.m`, back-EMF constant [V·s/rad] |
| `delaySteps` | Torque arrives this many 1 ms steps late, a whole number |
| `coulombFriction` | `[shoulder; elbow]` dry friction [N·m] |

`run_section8` runs 8.3 to 8.6 in a row, in 1 to 2 hours, and saves the text in `results/section8_log.txt`. `count_real_starts.m` counts how many starts worked. "Settled" means within 2 deg for at least the last 0.5 s. "Up" means still within 20 deg at the end, which can include a wobble.

### 8.1 Sensor noise and a state estimator
So far the controllers get perfect angles and speeds. Real encoders only give angles, so speeds must be estimated.
1. Give the controller only `q1` and `q2`, with noise added.
2. Compare two ways to get the speeds: a filtered difference, and an extended Kalman filter that predicts with `pendubot_dynamics.m`. A linear filter only works near upright, not during swing-up.
3. One filter step per 1 ms, with state estimate `xh` and covariance `P`:
   - **Update:** `e = y - xh(1:2)`, wrapped to ±pi. `S = P(1:2,1:2) + R`, `G = P(:,1:2)/S`, `xh = xh + G*e`, `P = P - G*P(1:2,:)`.
   - **Control:** compute the torque from `xh`.
   - **Predict:** `A = eye(4) + Ts*J`, where `J` is the numerical Jacobian of `pendubot_dynamics` at `xh`. Move `xh` forward with one Runge-Kutta step, then `P = A*P*A' + diag([0 0 qa^2 qa^2])*Ts^2`.
   - **Start:** `xh = [y; 0; 0]`, `P = diag([R(1,1) R(2,2) 4 4])`. `R` is the angle noise variance, at least `(1e-4)^2` rad².
4. Repeat the 5 deg, pulse and swing-up tests at several noise levels, with a fixed random seed.

**Done in Wesley's MATLAB.** The steps above describe the method. `check_noise_seeds` runs the 5 deg start, pulse and swing-up tests with 10 noise patterns per case, and no motor model or encoder steps. Noise is the standard deviation of each angle reading.

| Speeds from | Most noise where every run works | One level higher |
|---|---|---|
| Simple filter | 0.1 deg, all four controllers | 0.2 deg: 0 of 120 runs work |
| Kalman filter | 0.2 deg, all four controllers | 0.5 deg: 9 or 10 of 10 per test, except the PID pulse test, 6 of 10 |

- The Kalman filter gets the exact torque and the exact arm model, so these are best-case numbers.
- Only 0.05, 0.1, 0.2, 0.5 and 1 deg were tried.
- `results/speed_estimates.png` shows true against estimated speed. The other files are `noise_seeds.csv` and `noise_seeds.png`.
- Joyce's earlier results, the CSV files in `matlab/`, are single runs with one noise pattern. Use the files in `results/` instead.

### 8.2 Motor and encoder models
- **Encoder:** round each angle to `2*pi/counts`.
- **Motor:** add winding resistance, inductance, torque constant, back-EMF and a supply voltage limit. The available torque then drops with speed, unlike the fixed 3 N·m limit.
- Take the motor numbers from one real datasheet, name the part, and call it an example. Do not make them up.
- Rotor inertia adds to `p.a`, because the motor drives joint 1 directly.

Values for the example parts in the shared choices table:

| Part | Datasheet values |
|---|---|
| Motor | Rated 2.40 N·m at 1000 rpm, 7.5 A, 48 V. Torque constant 0.320 N·m/A, 0.42 ohm and 1.03 mH line to line, rotor inertia 1.60e-4 kg·m² |
| Encoders | 8000 counts per turn, so 0.045 deg per count. Starting torque up to 0.98 mN·m |

A simple motor model treats the motor as one winding: `L*di/dt = V - R*i - ke*q1dot`, torque `kt*i`, with `V` limited to ±24 V. The winding reacts in about `L/R = 2.5` ms, slower than the 1 ms control step. So the controller's torque request needs a current loop, and the real torque will lag a little. This leaves out how the three phases switch.

- 3 N·m needs 9.4 A, which is above the rated 2.40 N·m, so it only works in short bursts.
- The sheet's back-EMF, 22 V per 1000 rpm, is 0.210 V·s/rad. That does not match the torque constant, and the sheet does not say why. Try both 0.210 and 0.320.
- Incremental encoders do not know the angle at power-up. Assume they are zeroed with the arm hanging at rest.

**Done in Wesley's MATLAB.**

`check_encoder_limit` uses 10 mild balance starts (within 5 deg and 0.2 rad/s) and 10 swing-ups, with no added noise. Runs that worked, balance / swing-up, of 10 each:

| Speeds from | Counts per turn | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|---|
| Kalman filter | 512 | 8 / 8 | 6 / 8 | 2 / 4 | 10 / 9 |
| Kalman filter | 1024 | 10 / 9 | 10 / 10 | 10 / 10 | 10 / 10 |
| Kalman filter | 8000 | 10 / 10 | 10 / 10 | 10 / 10 | 10 / 10 |
| Simple filter | 512 | 0 / 0 | 0 / 0 | 0 / 1 | 0 / 0 |
| Simple filter | 1024 | 8 / 10 | 10 / 8 | 8 / 10 | 10 / 7 |
| Simple filter | 8000 | 10 / 10 | 10 / 10 | 10 / 10 | 10 / 10 |

Nothing between 1024 and 8000 was tried. At 256 counts and below, almost nothing works.

`check_motor_seeds` uses the motor model with rotor inertia, 0.1 deg of noise, 8000 counts and the Kalman filter, with 20 noise patterns per case:

- All 320 runs with the motor worked, for both back-EMF values, on the 5 deg start and the swing-up.
- The highest voltage was 7.41 V of 24 V, with 0.320 V·s/rad. The highest current was 9.38 A, at the 3 N·m limit.
- Fuzzy swing-up time changes a lot with the noise pattern, 1.48 to 8.25 s, so don't draw conclusions from one run. The other three stay within 0.3 s.
- The Kalman filter gets the exact torque and arm model here too, so these are best-case numbers.

Files in `results/`: `encoder_limit.csv`, `encoder_limit.png`, `motor_seeds.csv` and `motor_seeds.png`.

### 8.3 Friction and time delay
**Done in Wesley's MATLAB.** `check_delay` and `check_friction` test one effect at a time, with perfect sensors and an ideal motor. The controllers are not told about either effect. Each uses 50 balance starts and 20 swing-ups.

**Delay**

| | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|
| 5 deg start, longest delay that settles within 2 deg | 9 ms | 8 ms | 8 ms | 9 ms |
| 5 deg start, longest delay that stays up | 24 ms | 22 ms | 23 ms | 22 ms |
| Balance starts settled at 5 ms, of 50 | 33 | 34 | 32 | 35 |
| Balance starts still up at 10 ms, none settled | 33 | 34 | 33 | 36 |

At 25 ms, nothing stays up.

**Dry friction**, `-Fc*tanh(qd/0.01)` at both joints:

| Balance starts settled, of 50 | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|
| 0 mN·m | 33 | 34 | 33 | 38 |
| 1 mN·m | 33 | 19 | 33 | 37 |
| 2 mN·m | 33 | 12 | 32 | 37 |
| 3 mN·m | 0 | 0 | 0 | 0 |
| 3 mN·m, still up | 33 | 34 | 32 | 37 |

- The elbow is the cause. With 3 mN·m at the elbow only, the average error is 2.0 to 2.6 deg. With 20 mN·m at the shoulder only, it stays below 0.1 deg for LQR, fuzzy and NMPC, and PID stays at about 0.5 deg.
- The smooth formula cannot hold the arm perfectly still, so real sticking is not modeled.

Files in `results/`: `delay.csv`, `delay_limits.csv`, `friction.csv`, `friction_joints.csv`, `delay.png` and `friction.png`.

### 8.4 Everything at once
**Done in Wesley's MATLAB.** `compare_controllers_real` repeats the tests from 6.1 with every effect on. Run `compare_controllers` first, because the ideal results come from its file.

The values were chosen before running:

| Effect | Value | Source |
|---|---|---|
| Angle noise | 0.1 deg | Assumption |
| Encoders | 8000 counts per turn, speeds from the Kalman filter | Example datasheet |
| Motor | Winding, back-EMF, 24 V limit and rotor inertia | Example datasheet, 24 V is a design choice |
| Delay | 2 ms | Assumption |
| Dry friction | 1 mN·m per joint | Elbow from the encoder datasheet, shoulder assumed |

| | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|
| Balance starts, ideal / realistic, of 100 | 67 / 66 | 70 / 70 | 68 / 66 | 76 / 71 |
| Swing-ups, ideal / realistic, of 50 | 50 / 50 | 50 / 50 | 50 / 49 | 50 / 50 |
| 5 deg start, time | 0.88 / 0.81 s | 2.47 / 2.20 s | 0.92 / 0.85 s | 0.88 / 0.80 s |
| 5 deg start, RMS torque | 0.091 / 0.237 N·m | 0.092 / 0.226 N·m | 0.094 / 0.342 N·m | 0.088 / 0.221 N·m |
| One hanging swing-up | 2.27 / 2.12 s | 5.32 / 5.46 s | 1.88 / 4.48 s | 1.41 / 1.46 s |

The fuzzy swing-up that doesn't settle is still up at the end.

- Do not call the realistic runs better where they are faster. Small changes shift when the arm comes close to upright.
- Runs are judged by the true angles. Start number `k` uses random seed `k`, so every controller gets the same noise.
- The controllers know the rotor inertia, and the Kalman filter knows the exact arm. 8.5 looks at wrong parameters.

Files in `results/`: `comparison_real_standard.csv`, `comparison_real_starts.csv` and `comparison_real.png`.

### 8.5 Wrong parameters
**Done in Wesley's MATLAB.** Every mass, length and friction value here is assumed, so `check_wrong_params` tests how much the results depend on them. It takes about 25 minutes.

- `vary_params.m` returns a true arm with `l1`, `l2`, `m1`, `m2`, `r1`, `r2`, `I1`, `I2` and friction changed. The ninth multiplier changes `b1` and `b2` together. It also recalculates `a`, `d`, `h`, `p`, `s` and `Etop`, because the dynamics use those. Changing only `m1` in `p` does nothing.
- The controllers keep the original `p`. Sensors and motor are ideal.
- The changes come from a fixed formula, so every controller gets the same 100 arms. Both model checks pass.

All nine parameters wrong at once, runs that worked of 100, 5 deg balance / swing-up:

| Largest change | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|
| ±5% | 100 / 100 | 100 / 95 | 100 / 99 | 100 / 100 |
| ±10% | 100 / 97 | 100 / 90 | 100 / 97 | 100 / 100 |
| ±20% | 100 / 92 | 100 / 89 | 100 / 83 | 100 / 99 |
| ±30% | 98 / 87 | 100 / 88 | 98 / 76 | 98 / 91 |

One parameter wrong at a time, 40 values from -30% to +30%, swing-ups that worked of 40:

| Parameter | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|
| `l1` | 36 | 38 | 34 | 40 |
| `m2` | 40 | 40 | 37 | 40 |
| `r1` | 39 | 38 | 40 | 40 |
| `r2` | 40 | 40 | 38 | 40 |
| `l2`, `m1`, `I1`, `I2`, friction | 40 | 40 | 40 | 40 |

- `l1` hurts most overall, with 12 failed runs across the four controllers. The largest single drop is fuzzy with a wrong `l1`.
- NMPC works for every single change.
- Changing `l2` alone does nothing, because the center of mass and inertia are separate parameters here.

Files in `results/`: `wrong_params.csv`, `wrong_params_single.csv` and `wrong_params.png`. `plot_wrong_params` redraws the figure without rerunning the test.

### 8.6 Recovery map
**Done in Wesley's MATLAB.** `recovery_map` starts each controller at rest on a 21 x 21 grid, ±40 deg on `q1` and ±60 deg on `q2`, balance only, 5 s, with the ideal arm and the 90 deg cutoff.

| | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|
| Starts saved, of 441 | 179 (40.6%) | 191 (43.3%) | 181 (41.0%) | 201 (45.6%) |
| Median time | 1.08 s | 3.31 s | 1.08 s | 1.08 s |

Mirrored starts always gave the same result, as they should. The percentages depend on the size of the grid, so state the angle ranges with them. The figure is `results/recovery_map.png`.

---

## 9. Embedded code

### 9.1 Controller in C
The controller in plain C, as it would run on a microcontroller, tested against MATLAB.

**Done.** Joyce wrote the C code (`bdc0f6e`). The tests were repeated with the new default gains in Wesley's MATLAB on 2026-12-29, and all six passed. The full output is in `results/section9_checks.txt`, and every table is in [`firmware/README.md`](firmware/README.md).

To run them again, in MATLAB from `firmware/matlab`:
```matlab
check_section9
```
It writes the default gains to C (`export_gains`), builds the programs, makes the reference torques and runs all six tests. It needs a C compiler and Python 3. Run it after any change to `params.m` or `controller_params.m`.

| Check, Wesley's MATLAB | Result |
|---|---|
| C against MATLAB code, one step, `float`, 1000 random states each | Largest difference 2.3e-6 (LQR), 3.6e-6 (PID) and 4.0e-6 N·m (fuzzy) |
| The same for NMPC, 240 states | 0.014 N·m |
| Swing-up from hanging, `float` | 2.261 (LQR), 5.315 (PID), 1.873 (fuzzy) and 1.397 s (NMPC) |
| Random starts near hanging, three look-aheads | 240 of 240 balanced |
| NMPC with three optimizer steps and with one | 40 of 40 balanced |
| NMPC push recovery | 2 of 2, 0.77 s |

**Two tests have looser limits, for these reasons:**
- **Fuzzy with the fast look-ahead: 0.2 s instead of 0.05 s.** It switches to balance at a different moment and settles 0.16 s sooner than MATLAB (1.716 s).
- **NMPC in `float`: 97% of states within 0.03 N·m, not all of them.** Near some states, a tiny change makes its optimizer pick a different plan. This also happens in `double`, so it is not a translation mistake. All 240 states passed in MATLAB, but in a cloud test of 20,000 states 0.6% were over, by up to 1.8 N·m.

**The fast look-ahead has a cost.** The slowest LQR random start takes 6.92 s instead of 2.54 s, and the slowest PID one 8.11 s instead of 5.58 s. They sometimes switch to balance too early, fall back to swing-up and try again. All of them still balance.

**Main files:** `src/pendubot_control.c` has the controllers. In `matlab/`, `check_c_controllers.m`, `check_c_swingup.m`, `check_fast_swingup.m`, `check_fast_random_starts.m` and `check_nmpc_iterations.m` are the tests, and `host/check_push.py` is the push test.

- **`float` swings up the other way:** single precision rounds pi to just past straight down, so the wrapped angle reads -180 deg instead of +180 deg. The swing-up then pulls the other way, but its start-from-rest push (`c.kick`) keeps its sign. So the path is not an exact mirror image, and the time can differ too, by an amount that depends on the swing-up gains. This is not a translation mistake. When checking `float` code, start MATLAB from `double(single(pi))`, not `pi`. `versions/check_versions.m` does this in the column "MATLAB, float pi".

**Controller constants: [`docs/CONTROLLER_CONSTANTS.md`](docs/CONTROLLER_CONSTANTS.md).** It lists every constant by its C name, next to the MATLAB name, with the tuned and the default value. **The values are final** since 2026-12-29 (18.1). What to know:
- **Don't type them in by hand.** The four headers are already in `firmware/tuned/`, written by `export_tuned_gains` in Wesley's MATLAB: `pendubot_gains_lqr.h`, `pendubot_gains_pid.h`, `pendubot_gains_fuzzy.h` and `pendubot_gains_nmpc.h`.
- **`export_gains` writes the default gains**, not the tuned ones, to `firmware/src/pendubot_gains.h`. `check_section9` runs it for you.
- **One header per controller.** `PB_K`, `PB_P`, `PB_CHOLP`, `PB_Q`, `PB_R`, `PB_VCATCH`, `PB_VLOSE`, `PB_PREDICT_STEPS` and the swing-up gains (`PB_KP`, `PB_KD`, `PB_KE`, `PB_KX`, `PB_KICK`) now differ between controllers. To build one controller, copy its header over `src/pendubot_gains.h`. To switch controllers while running, the C code needs one set per controller, picked by `s->kind`.
- **No control law changed**, and the names are the same as in `pendubot_gains.h`.
- **NMPC:** `PB_K` was searched for directly. It is not the LQR gain for its Q and R, so don't recompute it.
- **The look-ahead length differs:** 280 steps for LQR, 120 for PID, 320 for fuzzy and 120 for NMPC, instead of 200, still 2 ms each. So it takes more time on the chip for LQR and fuzzy, and less for PID and NMPC. See the speed problem below.
- **Rounding matters more with the tuned gains.** From hanging, in a test outside MATLAB, the `double` code takes 1.62, 1.38, 1.51 and 0.99 s (LQR, PID, fuzzy, NMPC) and the `float` code 1.62, 1.26, 1.73 and 0.98 s, because the arm is caught at slightly different moments. `check_section9` tests only the default gains.
- **`PB_B2` is 0.0014 instead of 0.** This elbow friction is an assumption, set in `params.m` and used with both sets of gains. When comparing C with MATLAB, use `controller_params_tuned` with the tuned headers and `controller_params` with the default one.
- Keep gains, friction and masses out of `pendubot_control.c`. If a value has to move to the header, add it to both `export_gains.m` and `export_tuned_gains.m`.
- If a value changes later, run `export_tuned_gains` again and repeat the checks below. Then build the MuJoCo library again and repeat 13.3 and 13.4.

**Speed.** The chip has 168,000 clock cycles per 1 ms step. These are emulated instruction counts for a few example states. They are not timing, but a real chip usually needs at least one cycle per instruction.

| Work | Before | After | Available |
|---|---|---|---|
| Normal control step | 500 to 1,500 | Same | 168,000 |
| Look-ahead in `can_balance` | 275,000 to 384,000 | 56,000 to 78,000 | 168,000 |
| One NMPC solve | 4.86 million | 1.39 million | 1.68 million per 10 ms |

The faster versions are compile options. The normal build still copies MATLAB.

| Option | What it does | Same answer? |
|---|---|---|
| `PB_FAST_LOOKAHEAD` | Looks ahead with 40 steps of 10 ms instead of 200 steps of 2 ms | No, it can change when the arm switches |
| `PB_NMPC_REUSE_PREFIX` | Doesn't simulate the unchanged start of the plan again | Yes |
| `PB_NMPC_ONE_ITER` | One optimizer step per solve instead of three | No |

- The look-ahead now fits in a 1 ms step. An NMPC solve doesn't, so it can't run inside the 1 kHz timer. It could run in the main loop, planning from where the arm will be 10 ms later. That is not written.
- The fast look-ahead is fixed at 40 steps, 0.4 s, and ignores `PB_PREDICT_STEPS`. The tuned gains look 0.56, 0.24, 0.64 and 0.24 s ahead (LQR, PID, fuzzy, NMPC), so change it to 56, 24, 64 and 24 steps if the tuned headers are used. Without that they still swing up, but later (cloud test).
- Keep the fields of `pendubot_state` the same in the normal build, because `mujoco/run_controllers.py` copies that struct by hand.

Do not change the finished MATLAB controllers, because the README results depend on them.

Hardware code, such as timers and pins, goes in separate files so the controller itself runs on any computer. Use the pin table before section 8.

**Done when:** `check_section9` passes 6 of 6. C and MATLAB torques agree within 1e-4 N·m on 1000 random states for LQR, PID and fuzzy. For NMPC, 97% of 240 states are within 0.03 N·m. All four C versions also swing up and balance.

### 9.2 C code on a simulated microcontroller
Needs 9.1. Run the same C code on an emulated STM32F407 with Renode, which is free.

**Done.** Joyce wrote it, and it was repeated with the new default gains on 2026-12-29. `firmware/emulator_replay/check.py` sends recorded states to the emulated chip and compares the torques with the C code on the computer. Run it after `check_section9`. It needs Renode and the Arm GNU toolchain (`arm-none-eabi-gcc`).

These numbers are from a cloud run with Renode 1.16.1, not from Wesley's Mac.

| Test | Passed | Largest torque difference |
|---|---|---|
| States sent over serial, all four controllers | 42 of 42 | 0.0037 N·m |
| Controller called from a 1 kHz timer with the fast look-ahead, without NMPC | 36 of 36 | 7.2e-7 N·m |

**Limits:**
- NMPC is left out of the timer test, because one solve is about 8 times too long for a 1 ms step.
- This replays recorded states. The chip doesn't control a simulated arm in a loop.
- The serial test is built with `-ffp-contract=off`, so rounding is the same on the chip and the computer.

There is no encoder, speed estimate, motor, emergency stop or serial command code yet. Use `pcb/PIN_MAP.md` when writing any.

Emulators are usually not cycle-accurate, so do not claim real timing from this.

**Done when:** the emulated chip gives the same torques as 9.1.

---

## 10. Electronics

**Wesley's part. Do not work on it.** It is here only so the other parts fit with it. The board is designed in KiCad 10 and never ordered. The files are in `pcb/`. Read `pcb/README.md` for what is assumed or not checked. Call it "designed and rule-checked, not built or tested".

### 10.1 Parts and requirements
**Done.** See `pcb/parts_list.csv`, `pcb/PIN_MAP.md` and `pcb/POWER_DESIGN.md`. The main choices are also in the shared choices before section 8.

The board connects to the arm with three D-sub connectors: 5W5 for the motor and brake resistor, 26-pin for the encoders, and 9-pin for the Hall sensors and emergency stop. Pinouts are in `pcb/PIN_MAP.md`.

### 10.2 Schematic
**Done.** Open `pcb/pendubot_controller.kicad_pro`, or read `pcb/pendubot_controller_schematic.pdf`. The electrical rules check (ERC) shows 0 errors. KiCad 10.0.0 also shows 9 harmless library warnings, for Q1 to Q9.

### 10.3 PCB layout
**Done.** Open `pcb/pendubot_controller.kicad_pcb`. The board is 100 x 100 mm with 4 copper layers and M3 holes on a 90 mm square. It is also in the draft CAD, on the base. `cad/CAD_NOTES.md` has the details.

### 10.4 Checks and exports
**Done.** In KiCad 10.0.0 the design rules check (DRC) shows 0 errors and 0 unconnected items, and the board matches the schematic. The layout PDF, pictures, STEP file and fabrication files are in `pcb/exports/`. Heating, switching noise and USB signal quality were not simulated.

**Done when:** ERC and DRC show no errors, or each remaining one is explained. Passing them does not prove the circuit works, so say it was rule-checked, not tested.

---

## 11. 3D model and stress

**Wesley's part. Done.** The final files are listed below. `drafts/simscape_and_stress/` only keeps old drafts, and its numbers are out of date. `run_section11` in `matlab/` reruns the MATLAB part and saves the text in `results/section11_log.txt`.

### 11.1 3D model in Simscape Multibody
**Done in Wesley's MATLAB, 7 of 7 checks passed.** A second model of the arm. Simscape works out the motion from the bodies and joints, so it checks the equations independently.

```matlab
cd simulink
build_simscape_model    % builds pendubot_simscape.slx, needs Simscape Multibody
test_simscape           % 7 checks
simscape_video          % saves results/simscape_swingup.mp4
```

| Check | Result | Limit |
|---|---|---|
| 2 s fall, solid-bar masses, largest angle difference | 1.1e-6 rad | 1e-4 |
| 2 s fall, CAD masses, largest angle difference | 2.0e-8 rad | 1e-4 |
| LQR swing-up, first 1 s, largest angle difference | 1.3e-6 rad | 1e-3 |
| LQR swing-up, time to stay within 2 deg | 2.271 s in both | 0.02 s apart |

The other three checks are the final angle, the torque limit and the final mode. The limits are test choices.

- The CAD shapes are for looks only. Masses, centers of mass and inertias come from `params.m`, so both models describe the same arm.
- `cad/export_simscape.py` makes the shape files in `cad/step/simscape/`. Rerun it if the CAD changes.
- The video is drawn in a normal figure, because Mechanics Explorer needs Java, which Wesley's MATLAB does not have.

Files in `results/`: `simscape_check.csv`, `simscape_fall.png`, `simscape_swingup.png` and `simscape_swingup.mp4`.

### 11.2 Stress check of the links
**Done for link 1.** `link_loads` ran in Wesley's MATLAB. It gets the joint forces from the simulated motion and does the hand calculation. `cad/link_fea.py` is the finite element run, done in Python in the cloud. It reads `results/link_loads.csv`.

```matlab
cd matlab
link_loads                      % loads, hand calculation, figure and 2 CSV files
```
```bash
# from the repo folder
pip install cadquery gmsh scikit-fem meshio scipy matplotlib
python cad/link_fea.py          # finite elements, link_fea.csv and link_fea.png
```

**Loads.** The worst case is a fall from 5 deg with the motor off, not the swing-up. The elbow force is 47.7 N in the fall and at most 23.8 N in a swing-up.

| Largest load on link 1 | Solid-bar masses | CAD masses |
|---|---|---|
| Pull along the link | 57.9 N | 68.4 N |
| Bending in the plane of motion | 3.02 N·m | 2.91 N·m |
| Bending out of the plane | 0.68 N·m | 0.68 N·m |
| Twist | 0.12 N·m | 0.13 N·m |

**Stress at the middle of link 1.** The hand and finite element results agree to every digit shown:

| | Solid-bar masses | CAD masses |
|---|---|---|
| Pull | 0.18 MPa | 0.21 MPa |
| Bending in the plane | 1.11 MPa | 1.07 MPa |
| Bending out of the plane | 2.01 MPa | 2.00 MPa |
| **Peak, at a screw hole, finite elements only** | **8.1 MPa** | **8.2 MPa** |
| Share of the 240 MPa yield strength | About 1/30 | About 1/29 |

The last mesh refinement changed the solid-bar peak by about 1%.

**Limits, to state with the result:**
- Only link 1 was checked, with runs of 8 s.
- The peak loads are applied together, as if they happened at the same moment. That is on the safe side.
- Impacts, fatigue, screw contact and screw preload are not included.
- The masses are assumed. The yield strength is a published minimum for 6061-T6.

Files in `results/`: `link_loads.csv`, `link_loads_runs.csv`, `link_loads.png`, `link_fea.csv` and `link_fea.png`.

---

## 12. Tools

**Wesley's part. Done.**

### 12.1 Automatic tests on GitHub
**Done.** `.github/workflows/tests.yml` runs the quick MATLAB and Simulink checks on GitHub when `matlab/`, `simulink/` or that file changes. It can also be started by hand from the Actions tab. The repo is public, so GitHub's MATLAB actions license MATLAB and Simulink for free. MATLAB Coder and Compiler are not included.

`matlab/run_all_checks.m` runs the three quick scripts and stops with an error if any of them fails. **It passed in Wesley's MATLAB, 3 of 3:** `quick_check` 10 of 10, `validate_plant` 6 of 6 and `check_lqr` 5 of 5.
- `quick_check` runs in the base workspace, because Simulink reads `p`, `c` and `x0` from there. The others run in their own function, because `validate_plant` starts with `clear`.
- It also counts the PASS lines, so a script that stops early or skips Simulink fails.
- To add a check, add one row to the list in `run_all_checks.m`. Leave out the slow ones, `compare_controllers` and `check_added_mass`.
- Running it redraws some figures in `results/`, so git may list them as changed.

**Checked on GitHub, with MATLAB R2026b:**
- [The run on `main`](https://github.com/honwesley/pendubot/actions/runs/52252998122) is green, with 21 of 21 PASS lines.
- [A test run](https://github.com/honwesley/pendubot/actions/runs/52253657785) with the LQR balance gain multiplied by 0.3 is red, as it should be. The three LQR runs in `quick_check` failed and the other 18 lines passed.

After every push that changes code, look at the Actions tab. If the run is red, fix the code, not the pass limits.

### 12.2 MATLAB app with sliders
**Done.** Run `pendubot_app` from the `matlab` folder. Choose the controller, starting angle, push size, added mass and torque limit, then press Run to see the animation and plots. It uses `run_case.m`, the same function as the check scripts.

`check_app` sets the controls, presses Run and compares every state and torque with a direct `run_case` call. **It passed 8 of 8 in Wesley's MATLAB:** a swing-up and a run with all settings changed, for each controller. It saves a picture of the app as `results/app.png`.

---

## 13. MuJoCo simulation

The same arm in MuJoCo, a free physics engine, with the project's controllers running in it. MuJoCo works out the motion from the bodies and joints, so it checks the MATLAB equations independently. This is separate from the Simscape model in 11.1, and both are required.

**Joyce wrote 13.1 to 13.3, and they are done.** All the checks passed on a fresh copy in the cloud with MuJoCo 4.2.0. The numbers below come from that cloud run, not from Wesley's or Joyce's computer. The video, 13.4, is done too.

`mujoco/README.md` has the setup, build and run steps. They were tried on Linux, not yet on a Mac. MATLAB is only needed to export new comparison data. In short, from the repo folder:

```bash
pip install mujoco numpy pillow imageio imageio-ffmpeg
gcc -O2 -shared -fPIC -DPB_DOUBLE -Ifirmware/src firmware/src/pendubot_control.c -lm -o mujoco/libpendubot.so
python mujoco/check_plant.py          # 13.2
python mujoco/check_lqr.py            # 13.3
python mujoco/run_controllers.py      # 13.3, swing-up
python mujoco/check_disturbance.py    # 13.3, push
python mujoco/record_video.py         # 13.4
```
Build the C library again after every change in `firmware/src/`.

**Three small fixes after the review, all added:**
1. `run_controllers.py` and `check_disturbance.py` exit with an error if any controller fails. Tested in the cloud with a good model and a deliberately broken one.
2. `mujoco/README.md` is new.
3. `export_mujoco_reference.m` also saves the LQR gain in `mujoco/reference/lqr_gain.csv`. It ran in Wesley's MATLAB and gave the same gain as before.

### 13.1 Build the arm in MuJoCo
**Done.** The model is `mujoco/pendubot.xml`. Its lengths, masses, inertias, friction and torque limit are the same as in `params.m`, and they are still assumed values. `mujoco/view_model.py` shows the upright, hanging and leaning poses.

- MuJoCo uses exactly what is typed, so do not round the masses. If `params.m` changes, change the XML file too.
- On a Mac, start the viewer with `mjpython mujoco/view_model.py`, not `python`.

**How it matches the convention in 1.2**
- MuJoCo's z axis is up. Each link points along +z when its angle is zero.
- The joint axis is +y, so positive angles turn from up toward +x. The `front` camera shows that as clockwise.
- `qpos = [q1, q2]` and `qvel = [q1dot, q2dot]`, in the same order as `x`.
- The third inertia value, `0.0001`, is a filler. It does not affect motion in the plane.
- The boxes are only for looks. Contacts are off, as in the MATLAB plant, so the links can pass each other.

### 13.2 Check it against the MATLAB plant
**Done.** `matlab/export_mujoco_reference.m` saves the MATLAB data in `mujoco/reference/`, and `check_plant.py` compares MuJoCo with it:

| Check | Result, cloud run | Limit |
|---|---|---|
| Accelerations, 1000 random states and torques | Largest relative error 7.8e-10 | 1e-6 |
| 2 s free fall from `[0.3; 0.2; 0; 0]`, final state | Largest error 2.0e-7 rad or rad/s | 1e-5 |

The check also fails when it should: a mass that is wrong by 0.01% is caught.

### 13.3 Run the controllers in it
**Done, and repeated on 2026-12-29** with Joyce's finished C code and the new default gains. That run used a gains header made in Python. The one MATLAB wrote later has the same gains. The scripts call `firmware/src/pendubot_control.c` through `ctypes`, using the library built in `mujoco/README.md`. `mujoco/libpendubot.so` is in `.gitignore`, because it only works on the kind of computer that built it.

Each 1 ms step reads `x` from `qpos` and `qvel`, gets the torque from the C code, sets `data.ctrl[0]` and calls `mj_step` once. The push is `data.qfrc_applied[1] = 0.05` for 0.1 s, the same joint 2 torque as in `run_case.m`.

Time to stay within 2 deg, MuJoCo from the cloud run:

| | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|
| Swing-up, MuJoCo | 2.27 s | 5.32 s | 1.88 s | 1.41 s |
| Swing-up, MATLAB | 2.27 s | 5.32 s | 1.88 s | 1.41 s |
| Push, MuJoCo | 0.76 s | 2.04 s | 0.79 s | 0.77 s |
| Push, MATLAB | 0.76 s | 2.04 s | 0.79 s | 0.77 s |

- `check_lqr.py` runs LQR from a 5 deg start in plain Python. It settled in 0.88 s, the same as MATLAB.
- A check passes if the time is within 0.05 s of MATLAB, the controller ends in balance mode and the torque stays within 3 N·m.
- The times match because MuJoCo was given the same masses, friction and step as MATLAB. That supports the equations and the code. It does not show how a real arm would behave.

### 13.4 Record a video
**Done, and recorded again on 2026-12-29** with Joyce's finished C code and the new default gains. `python mujoco/record_video.py` saves `results/mujoco_swingup.mp4`. It checks the swing-up times against MATLAB first and saves nothing if they don't match.

The video is 11.5 s in real time. All four controllers run side by side: swing-up, balance, then a 0.05 N·m push on joint 2 from 8.0 to 8.1 s. The video says that it is a simulation with assumed values.

The swing-up times are the same as in 13.3. After the push, PID takes 2.08 s instead of the 2.04 s in 13.3, because it is still settling from the swing-up.

---

## 14. Reinforcement learning controller

**Wesley's part, done.** A fifth controller that learned by trial and error in the MuJoCo model. One small network swings the arm up and balances it. It uses no equations, no LQR and no switching rule. `rl/README.md` has the full settings, the reward and the commands.

### 14.1 Training setup
**Done.** `rl/pendubot_env.py` is a Gymnasium environment around `mujoco/pendubot.xml`.

- **What it sees:** `sin` and `cos` of both angles, `q1dot/10` and `q2dot/20`.
- **What it does:** one number from -1 to 1, times 3 N·m.
- **Control step:** a new torque every 10 ms. LQR, PID and fuzzy update every 1 ms, and NMPC solves every 10 ms.
- **Length of one training run:** 5 s. It ends early above 40 rad/s on `q1dot` or 80 rad/s on `q2dot`.
- **Reward for each step:** high when both links are upright and slow, with a small penalty on torque:

```
d      = |[q1, q2, 0.1*q1dot, 0.1*q2dot]|          distance from resting upright
height = (cos(q1) + cos(q1 + q2))/2                -1 hanging, 1 upright
reward = 0.3*(1 + height)/2 + 0.3*exp(-(d/0.5)^2) + 0.4*exp(-d/0.05) - 0.01*action^2
```

### 14.2 Train it
**Done.** The method is SAC from `stable-baselines3`. Each network has two hidden layers of 64.

- **Networks:** three for swing-up and balance, seeds 1, 2 and 3, with 400,000 steps each. That took about 36 minutes per network on a cloud computer.
- **Balance only:** also trained, with 250,000 steps, as a first step. The comparison below does not use them.
- **Main settings:** learning rate from 7e-4 down to 5e-5, discount 0.99, batch size 256, 4 arms at once. `rl/runs/<task>_seed<n>/settings.json` has all of them, and `log.csv` next to it has the training curve.

| Training starts | Share | Range |
|---|---|---|
| Near hanging | 50% | 0.4 rad and 1.2 rad/s |
| Near upright | 30% | 30 deg and 1 rad/s |
| Anywhere | 20% | Any angle, up to 5 rad/s on link 1 and 8 rad/s on link 2 |

Every 10,000 steps the network ran from 60 fixed validation starts, and the best one was kept: most starts balanced first, then the lowest time and steady error. The 150 test starts were never used for training or picking.

To train again, from the repo folder:

```bash
pip install mujoco gymnasium stable-baselines3 matplotlib
python rl/train.py swingup 1      # task (swingup or balance), then seed. Replaces that seed's files
python rl/export_networks.py      # writes rl/networks/*.csv for MATLAB
python rl/plot_training.py        # training curves
python rl/compare_rl.py           # tests the networks in MuJoCo and on the MATLAB equations
```
Training again can give slightly different networks.

### 14.3 Compare it with the other four
**Done in Wesley's MATLAB.** `compare_rl`, run from `rl/`, uses the same tests, starts, 90 deg cutoff and success rule as 6.1. It needs no toolbox, but the figure needs `results/comparison.mat` from `compare_controllers`.

```matlab
cd rl
compare_rl      % a few minutes
```
In MATLAB, `load_network('swingup_seed1')` reads a network and `rl_torque(x, net)` gives the torque. `run_case_rl.m` is `run_case.m` with the network inside, and holds each torque for 10 ms.

| | LQR | PID | Fuzzy | NMPC | RL, seeds 1 / 2 / 3 |
|---|---|---|---|---|---|
| Starts near upright, of 100 | 67 | 70 | 68 | 76 | 100 / 100 / 100 |
| Median time | 1.04 s | 3.14 s | 1.04 s | 1.07 s | 0.93 / 0.96 / 0.91 s |
| Swing-ups, of 50 | 50 | 50 | 50 | 50 | 50 / 50 / 50 |
| Median time | 2.12 s | 5.34 s | 1.84 s | 1.44 s | 0.97 / 0.99 / 1.00 s |
| 5 deg start | 0.88 s | 2.47 s | 0.92 s | 0.88 s | 0.49 / 0.57 / 0.40 s |
| Push, after it ends | 0.76 s | 2.04 s | 0.79 s | 0.77 s | 0.39 / 0.40 / 0.27 s |
| One hanging swing-up | 2.27 s | 5.32 s | 1.88 s | 1.41 s | 0.98 / 1.02 / 0.97 s |

The slowest of the 150 swing-ups took 1.14 s.

**State these limits next to the table:**
- It was trained without elbow friction, and not trained again after the friction was added.
- Ideal conditions only. The realistic tests are in 14.4.
- It trained on random starts from the same or slightly wider ranges than this test, though never on the test starts. The other four use their default gains.
- In the starts near upright, the other four may only use their balance controller. The network has one rule for everything, so it can also make swing-up moves, within the same 90 deg cutoff.
- Its steady error is 0.019 to 0.050 deg. LQR reaches about 4e-6 deg, PID 0.47 deg.
- Masses, friction and the 3 N·m limit are assumed.

Files in `results/`: `rl_standard.csv`, `rl_starts.csv` and `rl_comparison.png`.

### 14.4 Run it through the section 8 tests
**Done in Wesley's MATLAB.** `section8_rl`, run from `rl/`, takes 11 minutes. `section8_rl(true)` only checks that it runs. It tests all three networks, without training again, with the same settings, starts and noise seeds as the other four. The network gets the estimated state and holds each torque for 10 ms.

"Settled" means within 2 deg for at least the last 0.5 s. "Up" means within 20 deg at the end.

| Test | RL, seeds 1 / 2 / 3 | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|---|
| All effects at once, near upright, of 100 | 100 / 100 / 100 | 66 | 70 | 66 | 71 |
| All effects at once, swing-ups, of 50 | 50 / 50 / 50 | 50 | 50 | 49 | 50 |
| Median swing-up time then | 0.99 / 1.02 / 1.10 s | 2.16 s | 5.55 s | 1.67 s | 1.51 s |
| Recovery map, of 441 | 441 / 441 / 441 | 179 | 191 | 181 | 201 |
| Longest delay that settles | 8 / 7 / 8 ms | 9 ms | 8 ms | 8 ms | 9 ms |
| Longest delay that stays up | 18 / 16 / 16 ms | 24 ms | 22 ms | 23 ms | 22 ms |
| Arm up to 20% wrong, balance, of 100 | 97 / 95 / 95 | 100 | 100 | 100 | 100 |
| Arm up to 20% wrong, swing-up, of 100 | 96 / 96 / 95 | 92 | 89 | 83 | 99 |
| Arm up to 30% wrong, balance, of 100 | 85 / 79 / 85 | 98 | 100 | 98 | 98 |
| Arm up to 30% wrong, swing-up, of 100 | 80 / 78 / 82 | 87 | 88 | 76 | 91 |
| Noise 0.1 deg, simple filter, settled of 30 | 0 / 0 / 0 | 30 | 30 | 30 | 30 |
| Noise 0.1 deg, Kalman filter, settled of 30 | 30 / 30 / 30 | 30 | 30 | 30 | 30 |
| Noise 0.2 deg, Kalman filter, settled of 30 | 28 / 28 / 28 | 30 | 30 | 30 | 30 |
| Noise 0.5 deg, Kalman filter, settled of 30 | 13 / 13 / 13 | 27 | 25 | 27 | 27 |

- **Better** at big disturbances and with everything at once.
- **Worse** with late torque, when balancing a very different arm, and with noisy speeds. With the simple filter it stays up in every run at 0.05 and 0.1 deg, but never settles within 2 deg. With 20 ms delay, all 50 balance starts fall.
- **Dry friction:** it settles in every run up to 2 mN·m per joint. At 3 mN·m, seed 2 settles in 21 of 50 balance starts and the other seeds in none, but all stay up.
- **Encoders:** all 20 runs settle at 8000 counts with the Kalman filter, and 17 / 20 / 17 of 20 at 1024 counts.
- **Motor model:** 80 of 80 runs work for every seed.
- With all effects on, the slowest swing-up is 1.2 / 9.3 / 6.0 s, so a few runs settle late.

Files in `results/`: `rl_section8.csv`, `rl_section8_log.txt`, `rl_section8.png` and `rl_recovery_map.png`.

---

## 15. Web demo

**Done, but the live site needs an update.** `web/` has the new friction, swing-up gains and a 30 deg lean. The live site still has the older model until Wesley installs the new version. The demo is in the "Try it" section of [https://honwesley.github.io/honwesley-portfolio/projects/pendubot.html](https://honwesley.github.io/honwesley-portfolio/projects/pendubot.html). Its code is in `web/`. The site is in a different repo, `honwesley-portfolio`, and is personal, so make changes there only when Wesley asks.

### 15.1 Match it to the final controllers
**Done.** `web/pendubot.js` is a JavaScript version of the controllers and the switching rule in `matlab/`. New controls: a push on link 2 (0.05 N·m for 0.1 s), a 30 deg lean, and an extra tip mass of 0, 0.05, 0.1 or 0.2 kg.

```bash
node web/tests/check.cjs          # the standard tests, needs Node.js
node web/tests/check.cjs --all    # also the many-start tests
```
- **Standard tests:** all four controllers match the MATLAB times to the millisecond.
- **Many starts:** every count matches except NMPC with an unknown tip mass, which is one start off at 0.05, 0.1 and 0.2 kg (33, 30 and 24 instead of 32, 31 and 23 of 50). A few starts flip with rounding-size changes. The docs keep the MATLAB numbers.
- If a controller in `matlab/` changes, change `web/pendubot.js` too and run the check again.

### 15.2 Test it and publish
**Done.** Wesley published it, and it was tested on the live site at desktop and phone widths. Three tests on the live page gave the same times as MATLAB with the older model: LQR swing-up 2.28 s, LQR push recovery 0.75 s, and NMPC from a 32 deg lean 0.85 s.

If the demo changes, `web/PROMPT.md` has the installation steps for an LLM working in the portfolio repo, and `web/preview.html` shows how it should look. Wesley publishes it.

---

## 16. Poster and slides

**Wesley's part, started.** Drafts are in `poster/` and `slides/`, with the results so far. Sections 9 and 14 are still missing. Continue from these files.

For both:
- Use only final numbers from the README and the report files. Every placeholder must be replaced or removed before they are shown to anyone.
- Use one figure per point, mostly from `results/`, with little text.
- Keep the wording: simulation only, with assumed masses, friction and torque limit. The board is "designed and rule-checked, not built or tested".
- Save the source file and a PDF.

### 16.1 One-page poster
Show the problem, the model, the four controllers, the comparison and the main conclusion on one page. Put it in `poster/`. Print a small test page to check that the text is readable.

### 16.2 Slides
A simple order: the problem, the model, the controllers, the comparison, what happens in realistic conditions, the board, and what comes next. Put them in `slides/`. Test the videos on the computer that will be used to present.

**Done when:** no placeholders are left, every number matches the README, and Wesley approves both.

---

## 17. Report

The report already exists: `report/REPORT.tex` builds `report/REPORT.pdf`, and `report/REPORT.md` has the same content. It covers sections 2 to 8 and 10 to 14.3, and the first CAD draft. Add to it instead of starting a new one, and always change the `.tex` and `.md` files together.

### 17.1 Add the remaining results
Add each part when it is finished and checked, not before:

| From | What to add |
|---|---|
| 9 | How closely the C code matches MATLAB, the results on the simulated chip, and what was done about the speed problem |
| 14.4 | How the learned controller does in the section 8 tests |
| 18.1 | How the controllers were tuned, with the default and tuned results next to each other |

- Use only numbers from finished runs. Do not copy the ones marked **reference** or draft in this file.
- Say where each number came from: MATLAB, Python, the C code or the emulated chip.

### 17.2 Update the summary, limits and open items
1. Rewrite the summary so it includes the new results.
2. Update "Limits of this comparison" and "What is still open".
3. Add the new scripts, figures and videos to the file guide, and a line to the update log.
4. Keep the wording: simulation only, with assumed masses, friction and torque limit. The board is "designed and rule-checked, not built or tested".

### 17.3 Final read-through and PDF
1. Check every number against the README and the result files.
2. Rebuild the PDF, then look at every page for cut-off tables, missing figures and broken references.
3. Have Wesley and Joyce both read it.

**Done when:** the PDF matches the README, nothing finished is missing, and Wesley and Joyce approve it.

---

## 18. Final check and release

Do 18.1 before finishing the poster, slides and report, because they need its results. 18.2 to 18.4 come after everything except sections 19 and 20.

### 18.1 Tune the controllers and rerun the comparison
**Done in Wesley's MATLAB** with `compare_tuned`, about 35 minutes. Wesley wanted every controller to settle as fast as possible, so on 2026-12-29 these faster gains replaced an earlier tuned set. The default gains did not change. Default to tuned:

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
| All effects on, balanced, of 100 | 66 to 65 | 70 to 65 | 66 to 65 | 71 to 80 |
| All effects on, swing-ups settled, of 50 | 50 to 50 | 50 to 50 | 49 to 50 | 50 to 50 |
| All effects on, balance, torque travel | 183 to 117 N·m | 181 to 59 N·m | 307 to 174 N·m | 174 to 118 N·m |
| All effects on, most turns of link 2 | 1.1 to 9.4 | 1.2 to 7.0 | 9.5 to 6.1 | 0.8 to 2.1 |

- All 50 hanging and all 100 fast starts settle with both sets. The fast starts are at any angle, at up to 10 and 20 rad/s, for 15 s.
- Torque travel is the sum of all torque changes in a run, so smaller means smoother.
- **What got worse:**
  - The slowest swing-up near hanging takes longer for LQR (6.39 s instead of 2.67 s) and fuzzy (4.66 s instead of 2.66 s).
  - Link 2 can spin more near hanging with all four controllers, up to 9.4 turns with LQR.
  - PID saves 4 fewer balance starts, fuzzy 2 fewer and LQR 1 fewer.
  - NMPC copes much worse with 20 ms delay: 18 of 50 balance starts are still up instead of 32.
- Nothing settles within 2 deg with 20 ms delay, with either set. That row counts arms that are still up.
- **Method, state it next to the results:** a computer search in a fast copy of the model, for the shortest settling time that keeps most of the robustness. The gains were picked on other starts, not on the 150 test starts. Those were not new, though: an earlier tuned set had already been run on them.

Files in `results/`: `tuned_standard.csv`, `tuned_starts.csv`, `tuned.mat` and `tuned.png`.

- **The tuned gains** are in `controller_params_tuned.m`, a separate set for each controller. Each has its own balance gains, switching limits, look-ahead and swing-up gains. The default set has one swing-up for all four. All values are in [`docs/CONTROLLER_CONSTANTS.md`](docs/CONTROLLER_CONSTANTS.md).
- **Elbow friction:** `b2` is 0.0014 N·m·s/rad, an assumption, in both sets.
- **The default gains** are in `controller_params.m`. The balance gains came from the portfolio demo or were a first choice. The swing-up gains were made gentler on 2026-12-29. So 6.1 shows these settings, not the best each controller can do.

The steps, for a later tuning:

**Choose what to improve**
1. Decide what "better" means and write it down before tuning. For example: more starts saved, faster settling, or less torque. A faster controller usually needs more torque.
2. Pick tuning starts that are **separate from the test starts** in 6.1, for example random starts with a fixed seed from the same ranges. Tuning on the test starts would make the comparison unfair.
3. Give each controller a similar tuning effort, such as the same number of tries, and record it.

**Tune each controller**

| Part | What to change |
|---|---|
| LQR | `Q` and `R` |
| PID | The five numbers in `c.pid`. They do not follow `Q` and `R` |
| Fuzzy | `fuzzyScale` and the rule table in `fuzzy_torque.m`. Its inputs use the LQR gain |
| NMPC | Horizon, blocks, prediction step and optimizer steps. More of each costs more time per solve |
| Swing-up | `kp`, `kd`, `ke`, `kx` and `kick`, then `Vcatch`, `Vlose` and `Tpredict` |

- Change copies of the settings first, not `controller_params.m`. Every result in the README depends on the current gains.
- `Q` and `R` also change fuzzy, NMPC and the switching, because they all use `K` or `P`. Tune LQR first.
- The torque limit stays at 3 N·m.

**Rerun the comparison**
1. Run the tests from 6.1 with the tuned gains, once, on the untouched test starts. Then run the main section 8 tests.
2. Save to new file names, so the default results stay. Show default and tuned results next to each other, also where tuning made something worse.
3. Update `docs/CONTROLLER_CONSTANTS.md`, the document with every controller constant for the C code in 9.1.
4. Ask Wesley whether the tuned gains should become the default. If so, these need updating too: the gains in the C code (`export_gains`), `mujoco/reference/lqr_gain.csv`, `web/pendubot.js`, the expected times in the tests, and the videos.

**Done when:** one table shows the default and tuned results for all four controllers, with the tuning goal, the starts and the effort described next to it.

### 18.2 Same test in every version
**Done in Wesley's MATLAB.** `check_versions` in `versions/` runs every version and saves `versions.csv`, `versions.png` and `versions_log.txt` in `results/`. It makes its own temporary C gains from the MATLAB values, so it doesn't change `firmware/`. It uses the saved MuJoCo results if Python doesn't have the packages.

Swing-up from hanging, time to stay within 2 deg:

| Version | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|
| MATLAB, Simulink, Simscape, MuJoCo and C in `double`, all the same | 2.271 s | 5.320 s | 1.876 s | 1.412 s |
| MATLAB from the rounded start `double(single(pi))` | 2.261 s | 5.315 s | 1.873 s | 1.403 s |
| C in `float`, compared with the row above | 2.261 s | 5.315 s | 1.873 s | 1.397 s |
| C in `float` with the faster chip settings, not judged | 2.261 s | 5.315 s | 1.716 s | 1.409 s |

- The learned controller takes 0.983, 1.020 and 0.967 s (seeds 1 to 3), the same in MATLAB and MuJoCo.
- Across the 23 runs compared, the largest difference is 0.006 s. The limit is 0.05 s.
- MuJoCo ran in the cloud, the rest on Wesley's Mac.
- `versions.png` shows `q1` for MATLAB, Simulink, Simscape, MuJoCo and C in `double` on top of each other.

What it has to cover:
1. Run the hanging swing-up with LQR for 10 s in MATLAB, Simulink, Simscape, MuJoCo and the C code. Use the same start, masses and 1 ms step.
2. Add the other controllers wherever that version has them. The learned controller runs in MuJoCo and MATLAB.
3. Make one table of settling times, and one plot of `q1` with all versions on top of each other.
4. Settling times should agree within 0.05 s. Explain any larger difference instead of hiding it. Small differences grow during swing-up, so compare settling times and early motion, not every point.

### 18.3 Run everything from a fresh download
**Done in Wesley's MATLAB R2026b on 2026-12-29.** `check_fresh_download` in `versions/` downloads `main` from GitHub into a new folder and runs the main scripts there. On commit `e2e25d3`, 23 of 23 scripts passed in 11 minutes. The log is `results/fresh_download_log.txt`.

- Every CSV table those scripts write, and the exported gains, came out identical to the ones on GitHub. Only pictures, videos, `.mat` files and the rebuilt `pendubot_simscape.slx` differ as files.
- In the cloud, on the same commit, these also passed: the MuJoCo checks and video, `firmware/host/check_push.py`, the web demo check and `rl/compare_rl.py`.
- No links between files are broken, and there are no temporary files in the repo.

**Limits:**
- It was a new folder on Wesley's own Mac, not a new computer.
- The long section 8 tests were not repeated from the download. They passed in `rerun_all`. `check_fresh_download('long')` runs them, about 3 hours or more.
- The tuned set from 18.1 was not part of it.

If a script or a default gain changes before v1.0, push it and run `check_fresh_download` again.

### 18.4 Tag version 1.0
Only after 18.1 to 18.3 are done and everything is pushed to `main`. There is no license file, because Wesley decided on 2026-12-29 that none is needed. The user runs:

```bash
git checkout main
git pull
git tag -a v1.0 -m "Pendubot simulation 1.0"
git push origin v1.0
```
Then make a release from the tag on GitHub, with a short summary, the report PDF and `results/final_compare.mp4`.

**Done when:** v1.0 is on GitHub and a fresh download of it passes `quick_check`.

---

## 19. Launch video

A short product-launch style video of the project. Make it after section 18, because it uses the final numbers and footage. A script draft is in `video/SCRIPT.md`.

### 19.1 Script and shot list
1. Ask the user for the length, where it will be shown, and whether they want music or a voiceover.
2. Write a script with one line per shot. A simple order is: the problem, swing-up, the four controllers side by side, NMPC saving a 30 deg lean where LQR falls, results, then the repo link.
3. Footage to use: videos in `results/`, CAD images in `cad/images/`, and anything from sections 8 to 16.
4. Get the user's approval of the script before making anything.

### 19.2 Make the video
- Use only numbers from the README. Say clearly that this is a simulation, and do not suggest that hardware exists or is for sale.
- Only use music the user has the rights to use.
- Watch the whole video before handing it over.

**Done when:** the user approves the video and it is linked in the README.

---

## 20. Publish

**Wesley's part. Always the last section.** It is only the portfolio. Prepare the text and files, but do not change the portfolio unless Wesley asks.

### 20.1 Portfolio
1. Add the launch video to the [project page](https://honwesley.github.io/honwesley-portfolio/projects/pendubot.html). The site is in a different repo, `honwesley-portfolio`.
2. Finish the write-up on that page. Every number must match the README.
3. Say that it is a simulation with assumed masses, friction and torque limit, and that nothing was built. Credit Joyce, and link this repo.
4. Check the page on a phone and a laptop.

**Done when:** the video and final write-up are live on the portfolio.

---

## If something breaks

| Problem | Fix |
|---|---|
| `Undefined 'p'` or `'x0'` in Simulink | Run `init_pendubot` |
| Model won't open | `build_plant_model(true)` |
| `lqr` not found | Install Control System Toolbox |
| Arm falls right away | Check the sign: `tau = -K*z`, not `+K*z` |
| Arm spins near upright | Wrap the angles before using `K` |
| Results differ on long falls | Normal, the free motion is very sensitive |

---

## Appendix: current source files

Copies of the main `matlab/` files from sections 1 to 7, for an LLM that can't open the repo. Files from sections 8 to 15 are not copied here. Read them in the repo, or ask the user to paste them. **If the repo differs, the repo is right.**

### `matlab/params.m`
```matlab
function p = params()
%PARAMS  Pendubot physical parameters, limits and initial conditions (SI units).
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1  absolute angle of link 1 from vertically UP          [rad]
%   q2  angle of link 2 RELATIVE to link 1                   [rad]
%   Positive angles rotate from up (+y) toward +x (clockwise as drawn).
%   x = [q1; q2; q1dot; q2dot],  u = tau (motor torque, joint 1 only)
%   Upright: x = [0;0;0;0].  Hanging: x = [pi;0;0;0].
%   Positive tau accelerates q1 in the positive direction.

% --- Link geometry (design dimensions, 11 x 2 x 1/4 in) ---
in   = 0.0254;            % m per inch
p.l1 = 11*in;             % link 1 length [m]
p.l2 = 11*in;             % link 2 length [m]
w    = 2*in;              % link width [m]
t    = 0.25*in;           % link thickness [m]

% --- Mass, COM, inertia ---
% ASSUMPTION: each link is a plain solid bar, with no holes, encoder, coupling or
% fasteners. The project is simulation only, so nothing here was measured.
% The draft CAD in cad/ gives heavier estimates (see cad/CAD_NOTES.md). They are not used here.
rho  = 2700;              % 6061-T6 density, nominal handbook value [kg/m^3]
p.m1 = rho*p.l1*w*t;      % link 1 mass [kg]
p.m2 = rho*p.l2*w*t;      % link 2 mass [kg]
p.r1 = p.l1/2;            % motor shaft to link 1 COM [m]
p.r2 = p.l2/2;            % elbow pin to link 2 COM [m]
p.I1 = p.m1*p.l1^2/12;    % link 1 inertia ABOUT ITS COM [kg*m^2]
p.I2 = p.m2*p.l2^2/12;    % link 2 inertia ABOUT ITS COM [kg*m^2]
p.massSource = 'ASSUMPTION: solid-bar estimate, not measured';

% --- Environment and friction ---
p.g  = 9.81;              % gravity [m/s^2]
p.b1 = 0.002;             % ASSUMPTION from portfolio demo: shoulder viscous friction [N*m*s/rad]
p.b2 = 0.0014;            % ASSUMPTION: elbow viscous friction [N*m*s/rad]. Number from a different, real
                          % Pendubot (UCSC hybrid control paper), which gives no units. Was 0 before 2026-12-29.

% --- Actuator and timing ---
p.tauMax = 3;             % ASSUMPTION from portfolio demo: torque limit [N*m]
p.Ts     = 0.001;         % design choice from portfolio demo: 1 kHz control step [s]

% --- Initial conditions, x = [q1; q2; q1dot; q2dot] ---
p.x0_hang    = [pi; 0; 0; 0];            % at rest, hanging
p.x0_upright = [0; 0; 0; 0];             % at rest, upright
p.x0_balance = [deg2rad(5); 0; 0; 0];    % ASSUMPTION: 5 deg offset for balance tests

% --- Derived constants (modeling PDF, eqs. 18-20) ---
p.a = p.I1 + p.m1*p.r1^2 + p.m2*p.l1^2;
p.d = p.I2 + p.m2*p.r2^2;
p.h = p.m2*p.l1*p.r2;
p.p = (p.m1*p.r1 + p.m2*p.l1)*p.g;
p.s = p.m2*p.r2*p.g;
p.Etop = p.p + p.s;       % energy at rest upright, zero at motor shaft height [J]
end
```

### `matlab/pendubot_dynamics.m`
```matlab
function xdot = pendubot_dynamics(x, tau, p, taud)
%PENDUBOT_DYNAMICS  Nonlinear Pendubot state derivative (SI units).
%   xdot = pendubot_dynamics(x, tau, p)        no disturbance
%   xdot = pendubot_dynamics(x, tau, p, taud)  taud = [d1; d2] joint disturbance [N*m]
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1  absolute angle of link 1 from vertically UP          [rad]
%   q2  angle of link 2 RELATIVE to link 1                   [rad]
%   Positive angles rotate from up (+y) toward +x (clockwise as drawn).
%   x = [q1; q2; q1dot; q2dot],  tau = motor torque, joint 1 only.
%   Upright: x = [0;0;0;0].  Hanging: x = [pi;0;0;0].
%
% Solves M(q)*qdd + C(q,qd)*qd + G(q) + F*qd = [tau; 0] + taud.
% See docs/derivation.md. p comes from params().
% tau is NOT limited here. Apply p.tauMax before calling this function.

if nargin < 4
    taud = [0; 0];
end

q1  = x(1);
q2  = x(2);
q1d = x(3);
q2d = x(4);

s2  = sin(q2);
c2  = cos(q2);
s12 = sin(q1 + q2);

% Inertia matrix
M = [p.a + p.d + 2*p.h*c2,  p.d + p.h*c2;
     p.d + p.h*c2,          p.d];

% Everything else moved to the right-hand side
w1 = tau + taud(1) + p.h*s2*(2*q1d*q2d + q2d^2) + p.p*sin(q1) + p.s*s12 - p.b1*q1d;
w2 = taud(2) - p.h*s2*q1d^2 + p.s*s12 - p.b2*q2d;

qdd = M \ [w1; w2];

xdot = [q1d; q2d; qdd(1); qdd(2)];
end
```

### `matlab/pendubot_energy.m`
```matlab
function E = pendubot_energy(x, p)
%PENDUBOT_ENERGY  Total mechanical energy [J], zero potential at the motor shaft.
%   x is 4-by-N, one state per column. E is 1-by-N.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: E = p.Etop.  Hanging: E = -p.Etop.

c2 = cos(x(2,:));
T  = 0.5*(p.a + p.d + 2*p.h*c2).*x(3,:).^2 ...
   + (p.d + p.h*c2).*x(3,:).*x(4,:) ...
   + 0.5*p.d*x(4,:).^2;
V  = p.p*cos(x(1,:)) + p.s*cos(x(1,:) + x(2,:));
E  = T + V;
end
```

### `matlab/pendubot_linearize.m`
```matlab
function [A, B] = pendubot_linearize(p)
%PENDUBOT_LINEARIZE  Linear model about upright: dxdot = A*dx + B*dtau.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
%
% From pendubot-state-space.pdf, eqs. 12 to 15.

M0 = [p.a + p.d + 2*p.h, p.d + p.h; p.d + p.h, p.d];   % inertia at upright
Kg = [p.p + p.s, p.s; p.s, p.s];                       % gravity stiffness, destabilizing
F  = diag([p.b1, p.b2]);                               % viscous friction
A  = [zeros(2), eye(2); M0\Kg, -(M0\F)];
B  = [0; 0; M0\[1; 0]];
end
```

### `matlab/controller_params.m`
```matlab
function c = controller_params(p)
%CONTROLLER_PARAMS  Gains for swing-up, capture and balance.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
%
% All numbers here are design choices, not measurements. They come from the portfolio
% demo, except Tpredict, the NMPC settings and kp, kd, ke and kx of the swing-up.
% K and P are recomputed from p, so new masses update LQR and fuzzy automatically.
% Needs Control System Toolbox.

c.kind = 'lqr';               % balance controller: 'lqr', 'pid', 'fuzzy' or 'nmpc'

% --- Balance: LQR, tau = -K*z ---
c.Q = diag([10 40 1 1]);      % weights on q1, q2, q1dot, q2dot
c.R = 2;                      % weight on torque
[A, B] = pendubot_linearize(p);
[c.K, c.P] = lqr(A, B, c.Q, c.R);

% --- Balance: PID on link 1 plus PD on link 2's absolute angle ---
% Positive signs are right here: pushing link 1 one way whips link 2 the other way.
% Portfolio demo gains, NOT recomputed from p. Retune if the masses change.
c.pid.kp1 = 3.2789;   c.pid.kd1 = 2.58753;   c.pid.ki1 = 2.0;
c.pid.kp2 = 25.21231; c.pid.kd2 = 3.42211;

% --- Balance: fuzzy ---
c.fuzzyScale = 30;            % input and output scale [N*m]

% --- Balance: NMPC, same Q, R and P as LQR ---
c.nmpc.Ts      = 0.01;        % time between solves [s]
c.nmpc.horizon = 0.4;         % prediction length [s]
c.nmpc.blocks  = 8;           % torque changes in the plan
c.nmpc.h       = 0.005;       % prediction step [s]
c.nmpc.iters   = 3;           % most optimizer steps per solve
c.cholP = chol(c.P);          % so that z'*P*z = sum((cholP*z).^2)
c.nMem  = c.nmpc.blocks + 2;  % controller memory: PID integral, NMPC plan, NMPC countdown

% --- Energy swing-up ---
% Gentler than the demo's kp 6, kd 4, ke 80, kx 8, which could spin link 2 more than 20 turns.
c.kp = 4;                     % pulls link 1 toward upright [1/s^2]
c.kd = 1.6;                   % damps link 1 [1/s]
c.ke = 4.6;                   % energy pumping through link 1 rate
c.kx = 3;                     % energy pumping through link 2 rate
c.kick = 8;                   % extra push when the arm is at rest [rad/s^2]

% --- Switching, on the LQR cost-to-go V = z'*P*z ---
c.Vcatch = 40;                % consider balancing when V drops below this
c.Vlose  = 120;               % balance -> swing-up when V rises above this
c.Tpredict = 0.4;             % balance only if a simulation this long says it will hold [s]
end
```

### `matlab/swingup_control.m`
```matlab
function tau = swingup_control(x, p, c)
%SWINGUP_CONTROL  Energy swing-up torque [N*m], before the torque limit.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
%
% Picks a link 1 acceleration v that drives the energy toward p.Etop, then
% solves the equations of motion for the torque that produces it.

q1 = atan2(sin(x(1)), cos(x(1)));        % wrapped to [-pi, pi]
q1d = x(3);  q2d = x(4);
s2 = sin(x(2));  c2 = cos(x(2));  s12 = sin(x(1) + x(2));
Eerr = p.Etop - pendubot_energy(x, p);   % positive means too little energy

v = -c.kp*q1 - c.kd*q1d + Eerr*(c.ke*q1d + c.kx*q2d);
if abs(q1d) < 0.05 && abs(q2d) < 0.05 && abs(Eerr) > 0.2
    v = v + c.kick;                      % start moving from rest
end

M11 = p.a + p.d + 2*p.h*c2;  M12 = p.d + p.h*c2;  M22 = p.d;
q2dd = (-M12*v - p.h*s2*q1d^2 + p.s*s12 - p.b2*q2d)/M22;       % free elbow equation
tau  = M11*v + M12*q2dd - p.h*s2*(2*q1d*q2d + q2d^2) ...
     - p.p*sin(x(1)) - p.s*s12 + p.b1*q1d;                     % motor equation
end
```

### `matlab/balance_torque.m`
```matlab
function [tau, mem] = balance_torque(z, mem, p, c)
%BALANCE_TORQUE  Balance torque before the limit. z has wrapped angles.
% mem is controller memory, c.nMem-by-1: PID integral, NMPC plan, NMPC countdown.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.

switch c.kind
    case 'lqr'
        tau = -c.K*z;
    case 'pid'
        a1 = z(1);          w1 = z(3);             % link 1 angle and rate
        a2 = z(1) + z(2);   w2 = z(3) + z(4);      % link 2 ABSOLUTE angle and rate
        mem(1) = max(-0.5, min(0.5, mem(1) + a1*p.Ts));   % clamped integral (anti-windup)
        g = c.pid;
        tau = g.kp1*a1 + g.kd1*w1 + g.kp2*a2 + g.kd2*w2 + g.ki1*mem(1);
    case 'fuzzy'
        tau = fuzzy_torque(z, c);
    case 'nmpc'
        if mem(end) <= 0                           % time for a new plan
            mem(2:end-1) = nmpc_solve(z, mem(2:end-1), p, c);
            mem(end) = round(c.nmpc.Ts/p.Ts);
        end
        mem(end) = mem(end) - 1;
        tau = max(-p.tauMax, min(p.tauMax, -c.K*z)) + mem(2);   % first block of the plan
    otherwise
        error('Unknown controller: %s', c.kind);
end
end
```

### `matlab/fuzzy_torque.m`
```matlab
function tau = fuzzy_torque(z, c)
%FUZZY_TORQUE  25-rule Mamdani-type controller, min AND, weighted-average output.
%
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.

S  = c.fuzzyScale;                                        % scale [N*m]
e  = max(-1, min(1, -(c.K(1)*z(1) + c.K(2)*z(2))/S));     % combined angle error
de = max(-1, min(1, -(c.K(3)*z(3) + c.K(4)*z(4))/S));     % combined rate error
in = [-1 -0.4 0 0.4 1];                                   % NB NS ZE PS PB peaks
out = [-1 -0.5 0 0.5 1];                                  % output label values
rule = [1 1 1 2 3; 1 1 2 3 4; 1 2 3 4 5; 2 3 4 5 5; 3 4 5 5 5];  % row e, column de
w = min(member(e, in).', member(de, in));                 % 5x5 rule strengths
tau = S*sum(sum(w.*out(rule)))/sum(w(:));
end

function m = member(v, pk)
% Triangles with peaks at pk. Neighbouring triangles cross at 0.5.
m = zeros(1, 5);
i = find(v >= pk(1:4) & v <= pk(2:5), 1);
f = (v - pk(i))/(pk(i+1) - pk(i));
m(i) = 1 - f;  m(i+1) = f;
end
```

### `matlab/nmpc_solve.m`
```matlab
function v = nmpc_solve(z, v, p, c)
%NMPC_SOLVE  Find the torque plan v that minimizes the predicted cost from z.
%   v: plan from the previous solve, used as the starting guess. One value per block.
%   Gauss-Newton with a line search, on the full nonlinear model. No toolbox needed.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.

n  = c.nmpc;  nb = n.blocks;
W  = [v, zeros(nb,1)];                              % old plan, and plain LQR
[R, B] = nmpc_predict(z, W, p, c);
[J, i] = min(sum(R.^2, 1));
for it = 1:n.iters
    v = W(:,i);  r = R(:,i);  Jv = J;
    e = 1e-2*ones(nb,1);  e(B(:,i) + v >= 0) = -1e-2;          % step away from the active limit
    G = nmpc_predict(z, repmat(v, 1, nb) + diag(e), p, c);
    G = (G - repmat(r, 1, nb))./repmat(e.', size(G,1), 1);     % numerical Jacobian
    H = G.'*G;
    d = -(H + 1e-3*max(1e-6, trace(H)/nb)*eye(nb))\(G.'*r);
    W = repmat(v, 1, 5) + d*[1 0.5 0.25 0.1 0.03];             % line search
    W = max(-2*p.tauMax, min(2*p.tauMax, W));
    [R, B] = nmpc_predict(z, W, p, c);
    [J, i] = min(sum(R.^2, 1));
    if J >= Jv*(1 - 1e-6), return; end                         % no more improvement
end
v = W(:,i);
end
```

### `matlab/nmpc_predict.m`
```matlab
function [r, base] = nmpc_predict(z, V, p, c)
%NMPC_PREDICT  Simulate the nonlinear model ahead for several torque plans at once.
%   V: one plan per column, one row per time block, in N*m.
%   Applied torque: limit(limit(-K*z) + v). LQR keeps the prediction stable, v is
%   what the optimizer changes.
%   r: weighted residuals, one column per plan. Cost J = sum(r.^2), using the LQR
%   weights Q and R along the way and the LQR cost-to-go P at the end.
%   base: average limit(-K*z) torque in each block, same size as V.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
%
% The dynamics below are a many-at-once copy of pendubot_dynamics, for speed.
% check_nmpc compares the two. Change both together.

n = c.nmpc;  h = n.h;
[nb, m] = size(V);
per = round(n.horizon/nb/h);                       % prediction steps per block
x = repmat(z, 1, m);
wq = sqrt(h*diag(c.Q));  wr = sqrt(h*c.R);
r = zeros(5*nb*per + 4, m);  row = 0;
base = zeros(nb, m);
for b = 1:nb
    for j = 1:per
        e = [atan2(sin(x(1:2,:)), cos(x(1:2,:))); x(3:4,:)];
        ub   = max(-p.tauMax, min(p.tauMax, -c.K*e));
        u    = max(-p.tauMax, min(p.tauMax, ub + V(b,:)));
        base(b,:) = base(b,:) + ub/per;
        r(row+(1:4),:) = repmat(wq, 1, m).*e;
        r(row+5,:)     = wr*u;
        row = row + 5;
        k1 = f(x, u, p);
        k2 = f(x + h/2*k1, u, p);
        k3 = f(x + h/2*k2, u, p);
        k4 = f(x + h*k3, u, p);
        x  = x + h/6*(k1 + 2*k2 + 2*k3 + k4);
    end
end
e = [atan2(sin(x(1:2,:)), cos(x(1:2,:))); x(3:4,:)];
r(row+(1:4),:) = c.cholP*e;
end

function xd = f(x, u, p)
s2 = sin(x(2,:));  c2 = cos(x(2,:));  s12 = sin(x(1,:) + x(2,:));
M11 = p.a + p.d + 2*p.h*c2;  M12 = p.d + p.h*c2;
w1 = u + p.h*s2.*(2*x(3,:).*x(4,:) + x(4,:).^2) + p.p*sin(x(1,:)) + p.s*s12 - p.b1*x(3,:);
w2 = -p.h*s2.*x(3,:).^2 + p.s*s12 - p.b2*x(4,:);
D  = M11*p.d - M12.^2;
xd = [x(3,:); x(4,:); (p.d*w1 - M12.*w2)./D; (M11.*w2 - M12.*w1)./D];
end
```

### `matlab/can_balance.m`
```matlab
function ok = can_balance(z, p, c)
%CAN_BALANCE  Would the chosen controller (c.kind) balance from here? Simulates c.Tpredict seconds ahead.
%   z = [q1; q2; q1dot; q2dot] with both angles wrapped to [-pi, pi].
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
%
% ok is true if the cost-to-go V stays below c.Vlose and ends lower than it
% started, with the torque limit applied. V is the LQR cost-to-go for every c.kind.

h  = 0.002;                                   % prediction step [s]
V0 = z.'*c.P*z;
x  = z;
ok = true;
mem = zeros(c.nMem, 1);                       % controller memory during the prediction
if strcmp(c.kind, 'nmpc'), c.kind = 'lqr'; end   % NMPC would be too slow here, and LQR is its fallback
for k = 1:round(c.Tpredict/h)
    e = [atan2(sin(x(1:2)), cos(x(1:2))); x(3:4)];
    if e.'*c.P*e > c.Vlose
        ok = false;
        return
    end
    [tau, mem] = balance_torque(e, mem, p, c);
    tau = max(-p.tauMax, min(p.tauMax, tau));
    k1 = pendubot_dynamics(x, tau, p);
    k2 = pendubot_dynamics(x + h/2*k1, tau, p);
    k3 = pendubot_dynamics(x + h/2*k2, tau, p);
    k4 = pendubot_dynamics(x + h*k3, tau, p);
    x  = x + h/6*(k1 + 2*k2 + 2*k3 + k4);
end
e  = [atan2(sin(x(1:2)), cos(x(1:2))); x(3:4)];
ok = e.'*c.P*e <= V0;
end
```

### `matlab/hybrid_controller.m`
```matlab
function [tau, mode, mem] = hybrid_controller(x, mode, p, c, mem)
%HYBRID_CONTROLLER  Swing-up plus capture logic. mode: 0 = swing-up, 1 = balance.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
%
% Call once per control step. Pass the returned mode and mem back in on the next step.
% mem is controller memory (see balance_torque). c.kind picks the balance controller.

if nargin < 5 || numel(mem) ~= c.nMem, mem = zeros(c.nMem, 1); end

wrap = @(a) atan2(sin(a), cos(a));
z = [wrap(x(1)); wrap(x(2)); x(3); x(4)];   % error from the nearest upright
V = z.'*c.P*z;                              % LQR cost-to-go, small near upright

if mode == 0 && V < c.Vcatch && can_balance(z, p, c)   % close, and it would hold
    mode = 1;  mem = zeros(c.nMem, 1);
elseif mode == 1 && V > c.Vlose
    mode = 0;
end

if mode == 1
    [tau, mem] = balance_torque(z, mem, p, c);
else
    tau = swingup_control(x, p, c);
end
tau = max(-p.tauMax, min(p.tauMax, tau));
end
```

### `matlab/add_tip_mass.m`
```matlab
function pt = add_tip_mass(p, m)
%ADD_TIP_MASS  Plant parameters with a point mass m [kg] at the tip of link 2.
%   Use the result as the true plant (pt in run_case). The controller keeps p.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.

pt = p;                          % only the derived constants change, the dynamics use nothing else
pt.a = p.a + m*p.l1^2;
pt.d = p.d + m*p.l2^2;
pt.h = p.h + m*p.l1*p.l2;
pt.p = p.p + m*p.l1*p.g;
pt.s = p.s + m*p.l2*p.g;
pt.Etop = pt.p + pt.s;
end
```

### `matlab/run_case.m`
```matlab
function r = run_case(kind, x0, T, d2, p, pt, c, useSwing)
%RUN_CASE  One closed-loop run in plain MATLAB.
%   kind: 'lqr', 'pid', 'fuzzy' or 'nmpc'.  d2: joint 2 pulse [N*m], on from 1.0 to 1.1 s.
%   p: parameters the controller believes.  pt: the true plant (use p if the same).
%   useSwing: true allows swing-up, false allows balance only. In balance-only runs the
%   motor switches off for good once link 1 passes 90 deg, which counts as a fall.
%   r.tFall is that time, or NaN if the arm did not fall.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.

c.kind = kind;
mode = 0;  mem = zeros(c.nMem, 1);
if ~useSwing, mode = 1;  c.Vlose = Inf; end
h = p.Ts;  N = round(T/h);
r.t = (0:N)*h;  r.x = zeros(4, N+1);  r.x(:,1) = x0;
r.tau = zeros(1, N);  r.mode = zeros(1, N);  r.cpu = zeros(1, N);  r.tFall = NaN;
for k = 1:N
    x  = r.x(:,k);
    if ~useSwing && isnan(r.tFall) && cos(x(1)) < 0, r.tFall = r.t(k); end   % fell
    if isnan(r.tFall)
        t0 = tic;
        [tau, mode, mem] = hybrid_controller(x, mode, p, c, mem);
        r.cpu(k) = toc(t0);
    else
        tau = 0;                               % motor off after a fall
    end
    r.tau(k) = tau;  r.mode(k) = mode;
    on = r.t(k) > 1.0 - h/2 && r.t(k) < 1.1 - h/2;
    d  = [0; d2*on];
    k1 = pendubot_dynamics(x, tau, pt, d);
    k2 = pendubot_dynamics(x + h/2*k1, tau, pt, d);
    k3 = pendubot_dynamics(x + h/2*k2, tau, pt, d);
    k4 = pendubot_dynamics(x + h*k3, tau, pt, d);
    r.x(:,k+1) = x + h/6*(k1 + 2*k2 + 2*k3 + k4);
end
end
```

### `matlab/run_lqr.m`
```matlab
function r = run_lqr(x0, T, d2, K, p)
%RUN_LQR  Balance-only LQR run in plain MATLAB, with the torque limit.
%   d2: joint 2 pulse [N*m], on from 1.0 to 1.1 s. Use 0 for none.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.

h = p.Ts;  N = round(T/h);
r.t = (0:N)*h;  r.x = zeros(4, N+1);  r.x(:,1) = x0;
r.tau = zeros(1, N);  r.cpu = zeros(1, N);
for k = 1:N
    x   = r.x(:,k);
    z   = [atan2(sin(x(1:2)), cos(x(1:2))); x(3:4)];
    tau = max(-p.tauMax, min(p.tauMax, -K*z));
    r.tau(k) = tau;
    on  = r.t(k) > 1.0 - h/2 && r.t(k) < 1.1 - h/2;
    d   = [0; d2*on];
    k1 = pendubot_dynamics(x, tau, p, d);
    k2 = pendubot_dynamics(x + h/2*k1, tau, p, d);
    k3 = pendubot_dynamics(x + h/2*k2, tau, p, d);
    k4 = pendubot_dynamics(x + h*k3, tau, p, d);
    r.x(:,k+1) = x + h/6*(k1 + 2*k2 + 2*k3 + k4);
end
end
```

### `matlab/run_metrics.m`
```matlab
function m = run_metrics(r, tPulseEnd)
%RUN_METRICS  Metrics for one run. Angles in degrees. tPulseEnd = 0 if no pulse.
%   r has t (1-by-N+1), x (4-by-N+1), tau (1-by-N) and cpu (1-by-N, seconds).
%   NaN means the run did not settle.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
band = 2;                                             % settling band [deg], a choice
ang  = atan2(sin(r.x(1:2,:)), cos(r.x(1:2,:)))*180/pi;
worst = max(abs(ang));
last = find(worst > band, 1, 'last');
if isempty(last), m.settle = 0;
elseif last == numel(r.t), m.settle = NaN;            % NaN means did not settle
else, m.settle = r.t(last+1); end
m.recovery  = max(0, m.settle - tPulseEnd);
if isnan(m.settle), m.recovery = NaN; end
m.peak1     = max(abs(ang(1,:)));
m.peak2     = max(abs(ang(2,:)));
s0 = sign(ang(1,1));
m.overshoot = max([0, -s0*ang(1,:)])*(s0 ~= 0);       % link 1, past upright
m.sse       = mean(worst(r.t >= r.t(end) - 1));       % last 1 s
m.tauPeak   = max(abs(r.tau));
m.tauRms    = sqrt(mean(r.tau.^2));
m.cpuMed    = median(r.cpu)*1e6;                      % [us]
m.cpuMax    = max(r.cpu)*1e6;
end
```

### `matlab/quick_check.m`
```matlab
%QUICK_CHECK  Does the project work on this computer? Takes about a minute.
% Run from the matlab folder. Changes no files in the repo.
% Compares a few runs with the results from the original computer (MATLAB R2026b).
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.

here = fileparts(mfilename('fullpath'));
if ~exist('lqr', 'file'), error('Control System Toolbox is missing.'); end
p = params();  c = controller_params(p);  d2 = 0;
fprintf('Mass data: %s\nTorque limit: %g N*m (assumption)\n\n', p.massSource, p.tauMax);
passed = 0;  total = 0;

% --- 1. Plant: energy stays constant with no friction and no torque ---
pf = p;  pf.b1 = 0;  pf.b2 = 0;
opt = odeset('RelTol', 1e-10, 'AbsTol', 1e-10);
[~, xs] = ode45(@(t,x) pendubot_dynamics(x, 0, pf), [0 5], [2; 0.5; 0; 0], opt);
E = pendubot_energy(xs.', pf);
ok = max(abs(E - E(1))) < 1e-6;  total = total + 1;  passed = passed + ok;
words = {'FAIL', 'PASS'};
fprintf('%s  Energy drift %.2g J (limit 1e-06)\n', words{ok+1}, max(abs(E - E(1))));

% --- 2. Controllers: time to stay within 2 deg ---
kinds  = {'lqr', 'pid', 'fuzzy', 'nmpc'};
tests  = {'5 deg start', 'Swing-up'};
starts = {p.x0_balance, p.x0_hang};  T = [4 7];
expect = [0.88 2.47 0.92 0.88; 2.27 5.32 1.88 1.41];        % from the original computer [s]
for j = 1:2
    for i = 1:4
        r = run_case(kinds{i}, starts{j}, T(j), 0, p, p, c, j == 2);
        m = run_metrics(r, 0);
        ok = abs(m.settle - expect(j,i)) < 0.02;  total = total + 1;  passed = passed + ok;
        fprintf('%s  %-11s %-5s %.2f s, expected %.2f s\n', words{ok+1}, tests{j}, kinds{i}, m.settle, expect(j,i));
    end
end

% --- 3. Simulink: swing-up in the saved model ---
if ~exist('sim', 'file') && ~exist('sim', 'builtin')
    fprintf('SKIP  Simulink is not installed\n');
else
    total = total + 1;
    try
        addpath(fullfile(here, '..', 'simulink'));
        load_system(fullfile(here, '..', 'simulink', 'pendubot_closed_loop.slx'));
        x0  = p.x0_hang;
        out = sim('pendubot_closed_loop', 'StopTime', '4');
        xs  = squeeze(out.x_log.Data);
        if size(xs, 2) ~= 4, xs = xs.'; end
        s = struct('t', out.x_log.Time(:).', 'x', xs.', 'tau', out.tau_log.Data(:).', 'cpu', 0);
        m = run_metrics(s, 0);
        ok = abs(m.settle - expect(2,1)) < 0.02;  passed = passed + ok;
        fprintf('%s  Simulink    lqr   %.2f s, expected %.2f s\n', words{ok+1}, m.settle, expect(2,1));
    catch err
        fprintf('FAIL  Simulink: %s\n', err.message);
        fprintf('      On a release older than R2026b, rebuild both models from the simulink folder:\n');
        fprintf('      build_plant_model(true); build_closed_loop_model(true)\n');
    end
end
fprintf('\n%d of %d checks passed.\n', passed, total);
```

### `matlab/check_swingup.m`
```matlab
%CHECK_SWINGUP  Swing-up and balance from hanging, in plain MATLAB (no Simulink).
% Run from the matlab folder. Saves ../results/swingup_matlab.png.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.

p = params();
c = controller_params(p);
h = p.Ts;  N = round(8/h);  t = (0:N)*h;
X = zeros(4, N+1);  X(:,1) = p.x0_hang;
U = zeros(1, N);  mode = zeros(1, N+1);

for k = 1:N                                   % torque held constant over each step
    [U(k), mode(k+1)] = hybrid_controller(X(:,k), mode(k), p, c);
    f  = @(x) pendubot_dynamics(x, U(k), p);
    k1 = f(X(:,k));  k2 = f(X(:,k) + h/2*k1);  k3 = f(X(:,k) + h/2*k2);  k4 = f(X(:,k) + h*k3);
    X(:,k+1) = X(:,k) + h/6*(k1 + 2*k2 + 2*k3 + k4);
end

ang  = atan2(sin(X(1:2,:)), cos(X(1:2,:)))*180/pi;    % wrapped to +-180 deg
last = find(max(abs(ang)) > 2, 1, 'last');            % 2 deg band is a test choice
fprintf('Mass data: %s\n', p.massSource);
if max(abs(ang(:,end))) < 0.1, r = 'PASS'; else, r = 'FAIL'; end
fprintf('%s  Final angle error = %.3g deg (limit 0.1)\n', r, max(abs(ang(:,end))));
fprintf('      Inside 2 deg from t = %.2f s, peak torque %.2f N*m, mode switches %d\n', ...
    t(last+1), max(abs(U)), sum(abs(diff(mode))));

fig = figure('Color', 'w');
subplot(3,1,1); plot(t, ang(1,:), '.', t, ang(2,:), '.', 'MarkerSize', 3); grid on;
ylabel('Angle [deg]'); legend('q1', 'q2'); title('Swing-up and balance from hanging');
subplot(3,1,2); plot(t(1:N), U, 'LineWidth', 1); grid on; ylabel('Torque [N m]');
subplot(3,1,3); plot(t, mode, 'LineWidth', 1.2); grid on; ylim([-0.1 1.1]);
ylabel('Mode'); xlabel('Time [s]');
print(fig, fullfile(fileparts(mfilename('fullpath')), '..', 'results', 'swingup_matlab.png'), '-dpng', '-r150');
```

### `matlab/check_random_starts.m`
```matlab
%CHECK_RANDOM_STARTS  Swing-up reliability from many random starts near hanging.
% Run from the matlab folder. Saves ../results/random_starts.png.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
%
% Start ranges, run length and the 2 deg band are test choices.

nRuns = 20;  T = 10;
p = params();  c = controller_params(p);
h = p.Ts;  N = round(T/h);
rng(1);                                            % same starts every time
settle = zeros(1, nRuns);  switches = zeros(1, nRuns);

for i = 1:nRuns
    x = [pi + 0.6*(rand-0.5); 0.6*(rand-0.5); 2*rand-1; 2*rand-1];
    mode = 0;  last = 0;
    for k = 1:N
        [tau, new] = hybrid_controller(x, mode, p, c);
        switches(i) = switches(i) + (new ~= mode);  mode = new;
        k1 = pendubot_dynamics(x, tau, p);
        k2 = pendubot_dynamics(x + h/2*k1, tau, p);
        k3 = pendubot_dynamics(x + h/2*k2, tau, p);
        k4 = pendubot_dynamics(x + h*k3, tau, p);
        x  = x + h/6*(k1 + 2*k2 + 2*k3 + k4);
        if max(abs(atan2(sin(x(1:2)), cos(x(1:2))))) > 2*pi/180, last = k; end
    end
    settle(i) = last*h;
    if settle(i) > T - 0.5, settle(i) = NaN; end   % NaN: did not settle in time
    fprintf('Run %2d of %d: inside 2 deg from %5.2f s, switches %d\n', i, nRuns, settle(i), switches(i));
end

good = ~isnan(settle);
fprintf('\nMass data: %s\n', p.massSource);
if all(good), r = 'PASS'; else, r = 'FAIL'; end
fprintf('%s  Balanced in %d of %d runs\n', r, sum(good), nRuns);
fprintf('      Median time %.2f s, slowest %.2f s, average switches %.1f\n', ...
    median(settle(good)), max(settle(good)), mean(switches));

fig = figure('Color', 'w');
subplot(2,1,1); bar(settle); grid on; ylabel('Time to 2 deg [s]');
title('Swing-up from random starts near hanging');
subplot(2,1,2); bar(switches); grid on; ylabel('Mode switches'); xlabel('Run');
print(fig, fullfile(fileparts(mfilename('fullpath')), '..', 'results', 'random_starts.png'), '-dpng', '-r150');
```

### `matlab/check_lqr.m`
```matlab
%CHECK_LQR  Section 4: linear model, Q and R comparison, balance and pulse tests.
% Run from the matlab folder. Saves two PNGs in ../results.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
%
% Start angle, pulse size and the 2 deg band are test choices.

p = params();  c = controller_params(p);
outdir = fullfile(fileparts(mfilename('fullpath')), '..', 'results');
fprintf('Mass data: %s\n\n', p.massSource);

% --- 4.1 Linear model ---
[A, B] = pendubot_linearize(p);
An = zeros(4);  e = 1e-6;                      % numerical derivative of the full model
for i = 1:4
    dx = zeros(4,1);  dx(i) = e;
    An(:,i) = (pendubot_dynamics(dx, 0, p) - pendubot_dynamics(-dx, 0, p))/(2*e);
end
Bn = (pendubot_dynamics(zeros(4,1), e, p) - pendubot_dynamics(zeros(4,1), -e, p))/(2*e);
report('Linear model vs numerical derivative', max(max(abs([A B] - [An Bn]))), 1e-4);
report('Controllable (0 = rank 4)', 4 - rank([B, A*B, A^2*B, A^3*B]), 0.5);
report('Slowest closed-loop eigenvalue, real part', max(real(eig(A - B*c.K))), 0);
fprintf('      Open-loop eigenvalues:   %s\n', num2str(sort(real(eig(A))).', '%9.3f'));
fprintf('      Closed-loop, real parts: %s\n', num2str(sort(real(eig(A - B*c.K))).', '%9.3f'));
fprintf('      K = [%s]\n\n', num2str(c.K, '%9.3f'));

% --- 4.2 Compare Q and R choices ---
names = {'Current', 'Less torque', 'More torque', 'Tighter angles', 'More damping'};
Qs = {[10 40 1 1], [10 40 1 1], [10 40 1 1], [40 160 1 1], [10 40 4 4]};
Rs = [2 8 0.5 2 2];
fprintf('%-15s %8s %9s %9s %9s %10s\n', 'Choice', 'Settle', 'Peak q1', 'Pulse q2', 'RMS tau', 'Max start');
for i = 1:numel(Rs)
    K  = lqr(A, B, diag(Qs{i}), Rs(i));
    m1 = run_metrics(run_lqr(p.x0_balance, 5, 0, K, p), 0);
    m2 = run_metrics(run_lqr(p.x0_upright, 5, 0.05, K, p), 1.1);
    lim = 0;                                   % largest link 1 start that settles, 1 deg steps
    for a = 15:45
        m = run_metrics(run_lqr([a*pi/180; 0; 0; 0], 4, 0, K, p), 0);
        if isnan(m.settle), break; end
        lim = a;
    end
    fprintf('%-15s %6.2f s %5.2f deg %5.2f deg %5.3f N*m %6d deg\n', ...
        names{i}, m1.settle, m1.peak1, m2.peak2, m1.tauRms, lim);
end

% --- 4.3 Balance and pulse tests with the gain in controller_params ---
fprintf('\n');
r1 = run_lqr(p.x0_balance, 5, 0, c.K, p);      m1 = run_metrics(r1, 0);
r2 = run_lqr(p.x0_upright, 5, 0.05, c.K, p);   m2 = run_metrics(r2, 1.1);
report('5 deg start: settling time [s]', m1.settle, 5);
report('Pulse: recovery time [s]', m2.recovery, 3.9);
fprintf('      5 deg start: peak %.2f / %.2f deg, torque peak %.2f, RMS %.3f N*m\n', ...
    m1.peak1, m1.peak2, m1.tauPeak, m1.tauRms);
fprintf('      Pulse:       peak %.2f / %.2f deg, torque peak %.2f, RMS %.3f N*m\n', ...
    m2.peak1, m2.peak2, m2.tauPeak, m2.tauRms);

plot_run(r1, 'LQR from 5 deg on link 1', fullfile(outdir, 'lqr_balance.png'));
plot_run(r2, 'LQR with a 0.05 N m pulse on joint 2, 1.0 to 1.1 s', fullfile(outdir, 'lqr_pulse.png'));

function report(name, value, limit)
    if value < limit, r = 'PASS'; else, r = 'FAIL'; end
    fprintf('%s  %s = %.3g (limit %.3g)\n', r, name, value, limit);
end

function plot_run(r, name, file)
    fig = figure('Color', 'w');
    subplot(2,1,1); plot(r.t, r.x(1:2,:)*180/pi, 'LineWidth', 1.5); grid on;
    ylabel('Angle [deg]'); legend('q1', 'q2'); title(name);
    subplot(2,1,2); plot(r.t(1:end-1), r.tau, 'LineWidth', 1.2); grid on;
    ylabel('Torque [N m]'); xlabel('Time [s]');
    print(fig, file, '-dpng', '-r150');
end
```

### `matlab/check_controllers.m`
```matlab
%CHECK_CONTROLLERS  Section 5: LQR, PID and fuzzy on the same three tests.
% Run from the matlab folder. Saves three PNGs in ../results.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
%
% Start angle, pulse size, run lengths and the 2 deg band are test choices.

p = params();  c = controller_params(p);
outdir = fullfile(fileparts(mfilename('fullpath')), '..', 'results');
kinds  = {'lqr', 'pid', 'fuzzy'};
tests  = {'5 deg start', 'Pulse', 'Swing-up'};
files  = {'controllers_balance.png', 'controllers_pulse.png', 'controllers_swingup.png'};
x0s    = {p.x0_balance, p.x0_upright, p.x0_hang};
T      = [5 5 10];
d2s    = [0 0.05 0];                               % joint 2 pulse [N*m]
fprintf('Mass data: %s\n', p.massSource);

for j = 1:3
    fprintf('\n%s\n', tests{j});
    fprintf('      %-6s %9s %18s %10s %10s\n', '', 'Settle', 'Peak q1 / q2', 'Peak tau', 'RMS tau');
    fig = figure('Color', 'w');
    for i = 1:3
        r = run_case(kinds{i}, x0s{j}, T(j), d2s(j), p, p, c, j == 3);
        m = run_metrics(r, 1.1*(d2s(j) ~= 0));     % pulse: time counted from its end
        if isnan(m.recovery), v = 'FAIL'; else, v = 'PASS'; end
        fprintf('%s  %-6s %7.2f s %7.2f /%7.2f deg %6.2f N*m %6.3f N*m\n', ...
            v, kinds{i}, m.recovery, m.peak1, m.peak2, m.tauPeak, m.tauRms);
        ang = atan2(sin(r.x(1:2,:)), cos(r.x(1:2,:)))*180/pi;
        subplot(3,1,1); hold on; plot(r.t, ang(1,:), '.', 'MarkerSize', 4);
        subplot(3,1,2); hold on; plot(r.t, ang(2,:), '.', 'MarkerSize', 4);
        subplot(3,1,3); hold on; plot(r.t(1:end-1), r.tau, 'LineWidth', 1);
    end
    subplot(3,1,1); grid on; ylabel('q1 [deg]'); title(tests{j}); legend('LQR', 'PID', 'Fuzzy');
    subplot(3,1,2); grid on; ylabel('q2 [deg]');
    subplot(3,1,3); grid on; ylabel('Torque [N m]'); xlabel('Time [s]');
    print(fig, fullfile(outdir, files{j}), '-dpng', '-r150');
end
```

### `matlab/check_nmpc.m`
```matlab
%CHECK_NMPC  Section 5.3: NMPC against LQR.
% Run from the matlab folder. Saves one PNG in ../results.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
%
% Start angles, pulse size, run lengths and the 2 deg band are test choices.

p = params();  c = controller_params(p);
outdir = fullfile(fileparts(mfilename('fullpath')), '..', 'results');
fprintf('Mass data: %s\nThis takes a few minutes.\n\n', p.massSource);

% --- 1. The fast prediction model matches pendubot_dynamics ---
z = [0.3; -0.4; 1; -2];  v = 0.2*ones(c.nmpc.blocks, 1);
r = nmpc_predict(z, v, p, c);
x = z;  h = c.nmpc.h;
for k = 1:round(c.nmpc.horizon/h)
    e = [atan2(sin(x(1:2)), cos(x(1:2))); x(3:4)];
    u = max(-p.tauMax, min(p.tauMax, max(-p.tauMax, min(p.tauMax, -c.K*e)) + 0.2));
    k1 = pendubot_dynamics(x, u, p);           k2 = pendubot_dynamics(x + h/2*k1, u, p);
    k3 = pendubot_dynamics(x + h/2*k2, u, p);  k4 = pendubot_dynamics(x + h*k3, u, p);
    x  = x + h/6*(k1 + 2*k2 + 2*k3 + k4);
end
e = [atan2(sin(x(1:2)), cos(x(1:2))); x(3:4)];
d = max(abs(c.cholP\r(end-3:end) - e));
if d < 1e-6, s = 'PASS'; else, s = 'FAIL'; end
fprintf('%s  Prediction model vs pendubot_dynamics = %.3g (limit 1e-06)\n\n', s, d);

% --- 2. Same three tests as the other controllers ---
tests = {'5 deg start', 'Pulse', 'Swing-up'};
x0s = {p.x0_balance, p.x0_upright, p.x0_hang};  T = [3 3 6];  d2s = [0 0.05 0];
cpu = [];
for j = 1:3
    r = run_case('nmpc', x0s{j}, T(j), d2s(j), p, p, c, j == 3);
    m = run_metrics(r, 1.1*(d2s(j) ~= 0));
    if isnan(m.recovery), s = 'FAIL'; else, s = 'PASS'; end
    fprintf('%s  %-11s settles in %.2f s, peak %.2f / %.2f deg, torque peak %.2f, RMS %.3f N*m\n', ...
        s, tests{j}, m.recovery, m.peak1, m.peak2, m.tauPeak, m.tauRms);
    if j < 3, cpu = [cpu, r.cpu(1:round(c.nmpc.Ts/p.Ts):end)]; end %#ok<AGROW>
end

% --- 3. Larger starts, where the torque limit matters ---
angles = [20 25 28 30 32 36];  R = cell(1, 2);
fprintf('\n%-16s %10s %10s\n', 'Start on link 1', 'LQR', 'NMPC');
for a = angles
    kinds = {'lqr', 'nmpc'};  t = [0 0];
    for i = 1:2
        r = run_case(kinds{i}, [a*pi/180; 0; 0; 0], 2.5, 0, p, p, c, false);
        m = run_metrics(r, 0);  t(i) = m.settle;
        if a == 30, R{i} = r; end
    end
    fprintf('%6d deg       %8.2f s %8.2f s\n', a, t);
end
fprintf('NaN means it did not settle in 2.5 s.\n');

% --- 4. Time per solve on this computer ---
fprintf('\nSolve time: median %.1f ms, worst %.1f ms. A new plan is due every %.0f ms.\n', ...
    1e3*median(cpu), 1e3*max(cpu), 1e3*c.nmpc.Ts);

% Traces stop when the arm falls (link 1 past 90 deg), because the motor is off after that.
fig = figure('Color', 'w');
for i = 1:2
    ang = R{i}.x(1:2,:)*180/pi;  n = numel(R{i}.t);  name = [upper(kinds{i}) ' from 30 deg: balances'];
    if ~isnan(R{i}.tFall)
        n = find(R{i}.t >= R{i}.tFall, 1);  name = [upper(kinds{i}) ' from 30 deg: falls'];
    end
    subplot(2,2,i); plot(R{i}.t(1:n), ang(:,1:n), 'LineWidth', 1.2); grid on; hold on;
    axis([0 1.5 -120 120]); ylabel('Angle [deg]'); title(name);
    if ~isnan(R{i}.tFall)
        plot(R{i}.t(n), ang(1,n), 'rx', 'MarkerSize', 10, 'LineWidth', 2);
        text(R{i}.t(n) + 0.06, ang(1,n), sprintf('Fell at %.2f s, motor off', R{i}.tFall));
    end
    legend('q1', 'q2', 'Location', 'southeast');
    n = min(n, numel(R{i}.tau));
    subplot(2,2,i+2); plot(R{i}.t(1:n), R{i}.tau(1:n), 'LineWidth', 1.2); grid on;
    axis([0 1.5 -3.3 3.3]); ylabel('Torque [N m]'); xlabel('Time [s]');
end
print(fig, fullfile(outdir, 'nmpc_vs_lqr.png'), '-dpng', '-r150');
```

### `matlab/compare_controllers.m`
```matlab
%COMPARE_CONTROLLERS  Sections 6.1 and 6.2: LQR, PID, fuzzy and NMPC on the same tests.
% Run from the matlab folder. Saves comparison.mat, two CSV tables and 2 figures in ../results.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
%
% Start ranges, number of starts, run lengths and the 2 deg band are test choices.
% The starts are spread evenly over the ranges by a fixed formula, so every controller
% and every computer gets the same ones.

clear standard sets                                         % in case older variables use these names
nSwing = 50;   rangeSwing = [0.3; 0.3; 1; 1];               % around hanging [rad, rad, rad/s, rad/s]
nBal   = 100;  rangeBal   = [30*pi/180; 30*pi/180; 1; 1];   % around upright
p = params();  c = controller_params(p);
kinds  = {'lqr', 'pid', 'fuzzy', 'nmpc'};  names = {'LQR', 'PID', 'Fuzzy', 'NMPC'};
outdir = fullfile(fileparts(mfilename('fullpath')), '..', 'results');
fprintf('Mass data: %s\nThis takes several minutes.\n', p.massSource);

% --- 1. Standard tests ---
tests = {'5 deg start', 'Pulse', 'Swing-up'};
x0s = {p.x0_balance, p.x0_upright, p.x0_hang};  T = [5 5 10];  d2s = [0 0.05 0];
fid = fopen(fullfile(outdir, 'comparison_standard.csv'), 'w');
fprintf(fid, 'test,controller,time_to_2deg_s,peak_q1_deg,peak_q2_deg,overshoot_q1_deg,steady_error_deg,peak_torque_Nm,rms_torque_Nm\n');
for j = 1:3
    fprintf('\n%s, %d s\n%-6s %8s %9s %9s %10s %11s %9s %8s\n', tests{j}, T(j), '', 'Time [s]', ...
        'Peak q1', 'Peak q2', 'Overshoot', 'Final error', 'Peak tau', 'RMS tau');
    for i = 1:4
        r = run_case(kinds{i}, x0s{j}, T(j), d2s(j), p, p, c, j == 3);
        m = run_metrics(r, 1.1*(d2s(j) ~= 0));
        if j ~= 1, m.overshoot = NaN; end                   % only defined for the 5 deg start
        row = [m.recovery m.peak1 m.peak2 m.overshoot m.sse m.tauPeak m.tauRms];
        fprintf('%-6s %8.2f %9.2f %9.2f %10.2f %11.2g %9.2f %8.3f\n', names{i}, row);
        fprintf(fid, '%s,%s,%.4g,%.4g,%.4g,%.4g,%.4g,%.4g,%.4g\n', tests{j}, names{i}, row);
        standard(j,i) = m; %#ok<SAGROW>
    end
end
fclose(fid);

% --- 2. Many starts ---
g = 1.1673039782614187;                                     % solves g^5 = g + 1
spread = @(n, range) repmat(range, 1, n).*(2*mod(0.5 + g.^(-(1:4).')*(1:n), 1) - 1);
sets(1).name = 'Balance only, starts near upright';
sets(1).x0 = spread(nBal, rangeBal);                             sets(1).T = 5;
sets(2).name = 'Swing-up, starts near hanging';
sets(2).x0 = spread(nSwing, rangeSwing) + repmat([pi;0;0;0], 1, nSwing);  sets(2).T = 10;
fid = fopen(fullfile(outdir, 'comparison_starts.csv'), 'w');
fprintf(fid, 'set,controller,balanced,starts,median_s,slowest_s,mean_mode_switches,median_rms_torque_Nm\n');
for s = 1:2
    n = size(sets(s).x0, 2);
    sets(s).time = NaN(4, n);  sets(s).rms = NaN(4, n);  sets(s).switches = zeros(4, n);
    late = 0;  solves = 0;  cpu = [];
    fprintf('\n%s, %d starts, %d s each\n', sets(s).name, n, sets(s).T);
    fprintf('%-6s %9s %11s %12s %9s %15s\n', '', 'Balanced', 'Median [s]', 'Slowest [s]', 'Switches', 'RMS tau [N m]');
    for i = 1:4
        for k = 1:n
            r = run_case(kinds{i}, sets(s).x0(:,k), sets(s).T, 0, p, p, c, s == 2);
            m = run_metrics(r, 0);
            if m.settle <= sets(s).T - 0.5, sets(s).time(i,k) = m.settle; end   % must hold 0.5 s
            sets(s).rms(i,k) = m.tauRms;
            sets(s).switches(i,k) = sum(diff([1 - (s == 2), r.mode]) ~= 0);
            if i == 4 && s == 1, cpu = [cpu, r.cpu(1:round(c.nmpc.Ts/p.Ts):end)]; end %#ok<AGROW>
        end
        ok = ~isnan(sets(s).time(i,:));  t = sort(sets(s).time(i,ok));
        if isempty(t), t = NaN; end
        row = [sum(ok), median(t), max(t), mean(sets(s).switches(i,:)), median([sets(s).rms(i,ok), NaN(1, ~any(ok))])];
        fprintf('%-6s %4d/%-4d %11.2f %12.2f %9.1f %15.3f\n', names{i}, row(1), n, row(2:5));
        fprintf(fid, '%s,%s,%d,%d,%.4g,%.4g,%.4g,%.4g\n', strrep(sets(s).name, ',', ''), names{i}, row(1), n, row(2:5));
    end
    if s == 1
        cpu = 1e3*cpu(cpu > 0);                             % zero means the motor was off
        fprintf('NMPC solve time on this computer: median %.1f ms, worst %.1f ms, over %.0f ms in %.1f%% of solves\n', ...
            median(cpu), max(cpu), 1e3*c.nmpc.Ts, 100*mean(cpu > 1e3*c.nmpc.Ts));
    end
end
fclose(fid);
save(fullfile(outdir, 'comparison.mat'), 'standard', 'sets', 'tests', 'names');

% --- 3. Figures ---
fig = figure('Color', 'w', 'Position', [100 100 1000 420]);  % share of starts balanced by time t
for s = 1:2
    subplot(1,2,s); hold on; grid on;  n = size(sets(s).x0, 2);
    for i = 1:4
        t = sort(sets(s).time(i, ~isnan(sets(s).time(i,:))));
        stairs([0 t sets(s).T], 100*[0 1:numel(t) numel(t)]/n, 'LineWidth', 1.6);
    end
    axis([0 sets(s).T 0 105]); xlabel('Time to stay within 2 deg [s]'); ylabel('Starts balanced [%]');
    title(sets(s).name); legend(names, 'Location', 'southeast');
end
print(fig, fullfile(outdir, 'comparison_starts.png'), '-dpng', '-r150');

fig = figure('Color', 'w', 'Position', [100 100 1000 800]);  % which balance starts worked
x0 = sets(1).x0*180/pi;
for i = 1:4
    subplot(2,2,i); hold on; grid on;  ok = ~isnan(sets(1).time(i,:));
    plot(x0(1,ok), x0(2,ok), 'o', 'Color', [0 0.45 0.74], 'MarkerFaceColor', [0 0.45 0.74], 'MarkerSize', 5);
    plot(x0(1,~ok), x0(2,~ok), 'x', 'Color', [0.85 0.33 0.10], 'MarkerSize', 8, 'LineWidth', 1.6);
    axis([-32 32 -32 32]); xlabel('Start q1 [deg]'); ylabel('Start q2 [deg]');
    title(sprintf('%s: %d of %d balanced (x = failed)', names{i}, sum(ok), numel(ok)));
end
print(fig, fullfile(outdir, 'comparison_region.png'), '-dpng', '-r150');
fprintf('\nSaved 2 figures, 2 tables and comparison.mat in results.\n');
```

### `matlab/check_added_mass.m`
```matlab
%CHECK_ADDED_MASS  Section 6.3: a mass on the tip of link 2 that the controllers don't know about.
% Run from the matlab folder. Saves added_mass.mat, added_mass.csv and added_mass.png in ../results.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
%
% Tip masses, start ranges, number of starts, run lengths and the 2 deg band are test
% choices. The starts use the same formula and ranges as compare_controllers.

masses = [0 0.05 0.1 0.2 0.4];                              % [kg]
nBal   = 50;   rangeBal   = [30*pi/180; 30*pi/180; 1; 1];   % around upright [rad, rad, rad/s, rad/s]
nSwing = 20;   rangeSwing = [0.3; 0.3; 1; 1];               % around hanging
p = params();  c = controller_params(p);
kinds  = {'lqr', 'pid', 'fuzzy', 'nmpc'};  names = {'LQR', 'PID', 'Fuzzy', 'NMPC'};
outdir = fullfile(fileparts(mfilename('fullpath')), '..', 'results');
nM = numel(masses);

% The plant with a tip mass matches a link 2 that includes the mass
m = 0.1;  q = p;                                            % combine link 2 and the mass by hand
q.m2 = p.m2 + m;  q.r2 = (p.m2*p.r2 + m*p.l2)/q.m2;
q.I2 = p.I2 + p.m2*(q.r2 - p.r2)^2 + m*(p.l2 - q.r2)^2;
q.a = p.I1 + p.m1*p.r1^2 + q.m2*p.l1^2;  q.d = q.I2 + q.m2*q.r2^2;  q.h = q.m2*p.l1*q.r2;
q.p = (p.m1*p.r1 + q.m2*p.l1)*p.g;       q.s = q.m2*q.r2*p.g;
x = [0.4; -0.7; 1.2; -2.1];
d = max(abs(pendubot_dynamics(x, 0.5, add_tip_mass(p, m)) - pendubot_dynamics(x, 0.5, q)));
if d < 1e-9, r = 'PASS'; else, r = 'FAIL'; end
fprintf('Mass data: %s\n%s  Tip-mass plant vs combined link = %.3g (limit 1e-09)\n', p.massSource, r, d);
fprintf('Link 2 without the tip mass is %.3f kg. This takes about 5 to 10 minutes.\n\n', p.m2);

g = 1.1673039782614187;                                     % solves g^5 = g + 1
spread = @(n, range) repmat(range, 1, n).*(2*mod(0.5 + g.^(-(1:4).')*(1:n), 1) - 1);
X = cell(1, 2);
X{1} = spread(nBal, rangeBal);
X{2} = spread(nSwing, rangeSwing) + repmat([pi;0;0;0], 1, nSwing);
T = [5 10];
time = {NaN(4, nM, nBal), NaN(4, nM, nSwing)};              % time to stay within 2 deg
pulse = NaN(4, nM);  peak = NaN(4, nM);  count = zeros(4, nM, 2);

fid = fopen(fullfile(outdir, 'added_mass.csv'), 'w');
fprintf(fid, 'tip_mass_kg,controller,balanced,balance_starts,swingups,swingup_starts,pulse_recovery_s,pulse_peak_q2_deg\n');
fprintf('%-9s %-6s %10s %10s %14s %14s\n', 'Tip mass', '', 'Balanced', 'Swing-ups', 'Pulse rec. [s]', 'Pulse pk q2');
for j = 1:nM
    pt = add_tip_mass(p, masses(j));
    for i = 1:4
        for s = 1:2
            for k = 1:size(X{s}, 2)
                r = run_case(kinds{i}, X{s}(:,k), T(s), 0, p, pt, c, s == 2);
                m = run_metrics(r, 0);
                if m.settle <= T(s) - 0.5, time{s}(i,j,k) = m.settle; end   % must hold 0.5 s
            end
            count(i,j,s) = sum(~isnan(time{s}(i,j,:)));
        end
        r = run_case(kinds{i}, p.x0_upright, 5, 0.05, p, pt, c, false);
        m = run_metrics(r, 1.1);  pulse(i,j) = m.recovery;  peak(i,j) = m.peak2;
        fprintf('%5.3f kg  %-6s %6d/%-3d %6d/%-3d %14.2f %10.2f deg\n', masses(j), names{i}, ...
            count(i,j,1), nBal, count(i,j,2), nSwing, pulse(i,j), peak(i,j));
        fprintf(fid, '%g,%s,%d,%d,%d,%d,%.4g,%.4g\n', masses(j), names{i}, ...
            count(i,j,1), nBal, count(i,j,2), nSwing, pulse(i,j), peak(i,j));
    end
end
fclose(fid);
save(fullfile(outdir, 'added_mass.mat'), 'masses', 'names', 'time', 'count', 'pulse', 'peak');

fig = figure('Color', 'w', 'Position', [100 100 1000 420]);
total = [nBal nSwing];  label = {'Balance only, starts near upright', 'Swing-up, starts near hanging'};
for s = 1:2
    subplot(1,2,s);
    plot(masses, 100*count(:,:,s).'/total(s), '-o', 'LineWidth', 1.6); grid on;
    axis([0 max(masses) 0 105]); xlabel('Unknown mass on link 2 tip [kg]'); ylabel('Starts that worked [%]');
    title(label{s}); legend(names, 'Location', 'southwest');
end
print(fig, fullfile(outdir, 'added_mass.png'), '-dpng', '-r150');
fprintf('\nSaved added_mass.png, added_mass.csv and added_mass.mat in results.\n');
```

### `matlab/animate_pendubot.m`
```matlab
function animate_pendubot(t, X, tau, p, name, events)
%ANIMATE_PENDUBOT  Play a run and save it as results/<name>.mp4.
%   animate_pendubot(t, X, tau, p, 'swingup')
%   t: times [s].  X: states, 4-by-N or N-by-4.  tau: torque [N*m].
%   events (optional): captions, one row each, {start time, end time, 'text'}.
%   Works on check_swingup output (t, X, U) and on Simulink logs.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.

if nargin < 6, events = cell(0, 3); end
fps = 30;                                          % video frame rate, plays in real time
t = t(:);
if size(X,1) ~= numel(t), X = X.'; end             % now N-by-4
tau = tau(:);
tau(end+1:numel(t)) = tau(end);                    % one torque per step, so pad the last

% Joint positions: up is +y, positive angles lean toward +x
ex = p.l1*sin(X(:,1));       ey = p.l1*cos(X(:,1));                 % elbow
tx = ex + p.l2*sin(X(:,1)+X(:,2));  ty = ey + p.l2*cos(X(:,1)+X(:,2));   % tip
ang = atan2(sin(X(:,1:2)), cos(X(:,1:2)))*180/pi;                  % wrapped [deg]
L = 1.15*(p.l1 + p.l2);

fig = figure('Color', 'w', 'Position', [100 100 1100 600], 'Resize', 'off');

axes('Position', [0.04 0.12 0.48 0.80]); hold on; grid on;
axis equal; axis([-L L -L L]);
xlabel('x [m]'); ylabel('y [m]');
ttl   = title('');
trail = plot(tx(1), ty(1), '-', 'Color', [0.80 0.80 0.80], 'LineWidth', 1);
link1 = plot([0 ex(1)], [0 ey(1)], '-', 'Color', [0.00 0.45 0.74], 'LineWidth', 9);
link2 = plot([ex(1) tx(1)], [ey(1) ty(1)], '-', 'Color', [0.85 0.33 0.10], 'LineWidth', 9);
plot(0, 0, 'ks', 'MarkerSize', 14, 'MarkerFaceColor', 'k');
elbow = plot(ex(1), ey(1), 'ko', 'MarkerSize', 7, 'MarkerFaceColor', 'w');

axes('Position', [0.60 0.57 0.37 0.35]); hold on; grid on;
plot(t, ang(:,1), '.', 'Color', [0.00 0.45 0.74], 'MarkerSize', 4);
plot(t, ang(:,2), '.', 'Color', [0.85 0.33 0.10], 'MarkerSize', 4);
cur1 = plot([0 0], [-180 180], 'k-');
axis([t(1) t(end) -180 180]); ylabel('Angle [deg]'); title('q1 (blue), q2 (orange)');

axes('Position', [0.60 0.10 0.37 0.35]); hold on; grid on;
plot(t, tau, '-', 'Color', [0.47 0.67 0.19]);
cur2 = plot([0 0], 1.1*p.tauMax*[-1 1], 'k-');
axis([t(1) t(end) 1.1*p.tauMax*[-1 1]]); ylabel('Torque [N m]'); xlabel('Time [s]');

axes('Position', [0 0 1 1], 'Visible', 'off'); axis([0 1 0 1]);
text(0.28, 0.02, sprintf('Simulation. Masses, friction and the %g N m limit are assumed.', p.tauMax), ...
    'HorizontalAlignment', 'center', 'FontSize', 10);

file = fullfile(fileparts(mfilename('fullpath')), '..', 'results', [name '.mp4']);
v = VideoWriter(file, 'MPEG-4');
v.FrameRate = fps;
open(v);
for tk = t(1):1/fps:t(end)
    if ~ishandle(fig), break; end                  % figure closed by the user
    k = find(t <= tk + 1e-9, 1, 'last');
    j = find(t >= tk - 0.5, 1);                    % tip trail: last 0.5 s
    set(trail, 'XData', tx(j:k), 'YData', ty(j:k));
    set(link1, 'XData', [0 ex(k)], 'YData', [0 ey(k)]);
    set(link2, 'XData', [ex(k) tx(k)], 'YData', [ey(k) ty(k)]);
    set(elbow, 'XData', ex(k), 'YData', ey(k));
    set([cur1 cur2], 'XData', [tk tk]);
    cap = '';
    for e = 1:size(events, 1)
        if tk >= events{e,1} && tk <= events{e,2}, cap = ['   ' events{e,3}]; end
    end
    set(ttl, 'String', [sprintf('Pendubot   t = %.2f s', tk) cap]);
    drawnow;
    writeVideo(v, getframe(fig));
end
close(v);
fprintf('Saved %s\n', file);
end
```

### `matlab/animate_compare.m`
```matlab
function animate_compare(runs, names, p, name, speed, events)
%ANIMATE_COMPARE  Play several runs side by side and save results/<name>.mp4.
%   runs: cell array of run_case results of the same length.  names: one label each.
%   speed: 1 is real time, 0.5 is half speed.
%   events: captions, one row each, {start time, end time, 'text'}. Use cell(0,3) for none.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.

fps = 30;
n = numel(runs);  t = runs{1}.t;  L = 1.15*(p.l1 + p.l2);
fig = figure('Color', 'w', 'Position', [100 100 1280 640], 'Resize', 'off');
w = 1/n;
for i = 1:n
    X = runs{i}.x;
    ex{i} = p.l1*sin(X(1,:));                 ey{i} = p.l1*cos(X(1,:)); %#ok<AGROW>
    tx{i} = ex{i} + p.l2*sin(X(1,:)+X(2,:));  ty{i} = ey{i} + p.l2*cos(X(1,:)+X(2,:)); %#ok<AGROW>
    ang{i} = max(abs(atan2(sin(X(1:2,:)), cos(X(1:2,:)))))*180/pi; %#ok<AGROW>  % worst angle

    axes('Position', [(i-1)*w+0.01, 0.40, w-0.02, 0.44]); hold on;
    axis equal; axis([-L L -L L]); set(gca, 'XTick', [], 'YTick', []); box on;
    ttl(i) = title(names{i}, 'FontSize', 15); %#ok<AGROW>
    trail(i) = plot(tx{i}(1), ty{i}(1), '-', 'Color', [0.8 0.8 0.8]); %#ok<AGROW>
    link1(i) = plot([0 ex{i}(1)], [0 ey{i}(1)], '-', 'Color', [0.00 0.45 0.74], 'LineWidth', 7); %#ok<AGROW>
    link2(i) = plot([ex{i}(1) tx{i}(1)], [ey{i}(1) ty{i}(1)], '-', 'Color', [0.85 0.33 0.10], 'LineWidth', 7); %#ok<AGROW>
    plot(0, 0, 'ks', 'MarkerSize', 10, 'MarkerFaceColor', 'k');

    axes('Position', [(i-1)*w+0.045, 0.14, w-0.06, 0.18]); hold on; grid on;
    plot(t(1:end-1), runs{i}.tau, '-', 'Color', [0.47 0.67 0.19]);
    cur(i) = plot([0 0], 1.1*p.tauMax*[-1 1], 'k-'); %#ok<AGROW>
    axis([0 t(end) 1.1*p.tauMax*[-1 1]]); xlabel('Time [s]');
    if i == 1, ylabel('Torque [N m]'); end
end
axes('Position', [0 0 1 1], 'Visible', 'off'); axis([0 1 0 1]); hold on;
head = text(0.5, 0.95, '', 'HorizontalAlignment', 'center', 'FontSize', 15);
text(0.5, 0.03, sprintf('Simulation. Masses, friction and the %g N m limit are assumed.', p.tauMax), ...
    'HorizontalAlignment', 'center', 'FontSize', 11);

file = fullfile(fileparts(mfilename('fullpath')), '..', 'results', [name '.mp4']);
v = VideoWriter(file, 'MPEG-4');  v.FrameRate = fps;
open(v);
for tk = 0:speed/fps:t(end)
    if ~ishandle(fig), break; end                  % figure closed by the user
    k = find(t <= tk + 1e-9, 1, 'last');  j = find(t >= tk - 0.5, 1);
    for i = 1:n
        set(trail(i), 'XData', tx{i}(j:k), 'YData', ty{i}(j:k));
        set(link1(i), 'XData', [0 ex{i}(k)], 'YData', [0 ey{i}(k)]);
        set(link2(i), 'XData', [ex{i}(k) tx{i}(k)], 'YData', [ey{i}(k) ty{i}(k)]);
        set(cur(i), 'XData', [tk tk]);
        s = names{i};
        if t(k) >= runs{i}.tFall, s = [s ': fell, motor off']; %#ok<AGROW>
        elseif ang{i}(k) < 2, s = [s ': within 2 deg']; end %#ok<AGROW>
        set(ttl(i), 'String', s);
    end
    cap = sprintf('t = %.2f s', tk);
    if speed ~= 1, cap = sprintf('%s   (%g x speed)', cap, speed); end
    for e = 1:size(events, 1)
        if tk >= events{e,1} && tk <= events{e,2}, cap = [cap '   ' events{e,3}]; end %#ok<AGROW>
    end
    set(head, 'String', cap);
    drawnow;
    writeVideo(v, getframe(fig));
end
close(v);
fprintf('Saved %s\n', file);
end
```

### `matlab/make_videos.m`
```matlab
%MAKE_VIDEOS  Section 7.1: all the final videos. Run from the matlab folder.
% Saves six MP4 files in ../results. Do not cover or resize the figure windows while it runs.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
%
% Run lengths, the push size and the 30 deg lean are test choices.

p = params();  c = controller_params(p);
kinds = {'lqr', 'pid', 'fuzzy', 'nmpc'};  names = {'LQR', 'PID', 'Fuzzy', 'NMPC'};
fprintf('Mass data: %s\nThis takes several minutes.\n\n', p.massSource);

% --- 1. One video per controller: swing-up, balance, then a push on link 2 ---
% Two runs joined end to end. The second starts from the exact state where the first ended,
% with the controller memory reset. The push is 0.05 N*m for 0.1 s.
T1 = 7;  T2 = 3.5;
push = {T1 + 1, T1 + 1.6, 'Push on link 2'};
runs = cell(1, 4);
for i = 1:4
    a = run_case(kinds{i}, p.x0_hang, T1, 0, p, p, c, true);
    b = run_case(kinds{i}, a.x(:,end), T2, 0.05, p, p, c, true);
    r = struct('t', [a.t, T1 + b.t(2:end)], 'x', [a.x, b.x(:,2:end)], 'tau', [a.tau, b.tau], 'tFall', NaN);
    m1 = run_metrics(a, 0);  m2 = run_metrics(b, 1.1);
    if isnan(m1.settle) || isnan(m2.settle), s = 'FAIL'; else, s = 'PASS'; end
    fprintf('%s  %-5s upright from %.2f s, back within 2 deg %.2f s after the push\n', ...
        s, names{i}, m1.settle, m2.recovery);
    animate_pendubot(r.t, r.x, r.tau, p, ['final_' kinds{i}], push);
    close(gcf);
    runs{i} = r;
end

% --- 2. All four side by side, the same runs ---
animate_compare(runs, names, p, 'final_compare', 1, push);
close(gcf);

% --- 3. All four from a 30 deg lean, balance only, half speed ---
for i = 1:4
    runs{i} = run_case(kinds{i}, [30*pi/180; 0; 0; 0], 2.5, 0, p, p, c, false);
end
animate_compare(runs, names, p, 'final_lean30', 0.5, {0, 0.3, 'Start: 30 deg lean'});
close(gcf);
```

### `simulink/init_pendubot.m`
```matlab
%INIT_PENDUBOT  Paths and workspace variables the Simulink model needs.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
simdir = fileparts(mfilename('fullpath'));
addpath(simdir, fullfile(simdir, '..', 'matlab'));
p        = params();
x0       = p.x0_balance;   % initial state used by the model
tau_test = 0;              % constant motor torque command [N*m]
c        = controller_params(p);   % controller gains
d2       = 0;              % joint 2 pulse size [N*m], on from 1.0 to 1.1 s
```

### `simulink/sfun_pendubot_controller.m`
```matlab
function sfun_pendubot_controller(block)
%SFUN_PENDUBOT_CONTROLLER  Swing-up and balance block. Input x, output [tau; mode].
% c.kind in the workspace picks the balance controller.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
setup(block);
end

function setup(block)
block.NumDialogPrms     = 2;
block.DialogPrmsTunable = {'Nontunable', 'Nontunable'};
block.NumInputPorts     = 1;
block.NumOutputPorts    = 1;
block.SetPreCompInpPortInfoToDynamic;
block.SetPreCompOutPortInfoToDynamic;
block.InputPort(1).Dimensions        = 4;
block.InputPort(1).DatatypeID        = 0;
block.InputPort(1).Complexity        = 'Real';
block.InputPort(1).SamplingMode      = 'Sample';
block.InputPort(1).DirectFeedthrough = true;
block.OutputPort(1).Dimensions       = 2;
block.OutputPort(1).DatatypeID       = 0;
block.OutputPort(1).Complexity       = 'Real';
block.OutputPort(1).SamplingMode     = 'Sample';
block.SampleTimes = [block.DialogPrm(1).Data.Ts 0];    % runs at 1 kHz
block.RegBlockMethod('PostPropagationSetup', @memory);
block.RegBlockMethod('InitializeConditions', @start);
block.RegBlockMethod('Outputs', @outputs);
block.RegBlockMethod('Update', @update);
end

function memory(block)
block.NumDworks = 2;
names = {'state', 'next'};                             % [mode; controller memory], now and next step
for i = 1:2
    block.Dwork(i).Name            = names{i};
    block.Dwork(i).Dimensions      = 1 + block.DialogPrm(2).Data.nMem;
    block.Dwork(i).DatatypeID      = 0;
    block.Dwork(i).Complexity      = 'Real';
    block.Dwork(i).UsedAsDiscState = (i == 1);
end
end

function start(block)
n = 1 + block.DialogPrm(2).Data.nMem;
block.Dwork(1).Data = zeros(n, 1);                     % start in swing-up
block.Dwork(2).Data = zeros(n, 1);
end

function outputs(block)
s = block.Dwork(1).Data;
[tau, mode, mem] = hybrid_controller(block.InputPort(1).Data, s(1), ...
    block.DialogPrm(1).Data, block.DialogPrm(2).Data, s(2:end));
block.Dwork(2).Data = [mode; mem];
block.OutputPort(1).Data = [tau; mode];
end

function update(block)
block.Dwork(1).Data = block.Dwork(2).Data;
end
```

### `simulink/build_closed_loop_model.m`
```matlab
function build_closed_loop_model(overwrite)
%BUILD_CLOSED_LOOP_MODEL  Create pendubot_closed_loop.slx from pendubot_plant.slx.
% build_closed_loop_model(true) replaces an existing file, including hand edits.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
if nargin < 1, overwrite = false; end
simdir = fileparts(mfilename('fullpath'));
evalin('base', sprintf('run(''%s'')', fullfile(simdir, 'init_pendubot.m')));

mdl  = 'pendubot_closed_loop';
file = fullfile(simdir, [mdl '.slx']);
if exist(file, 'file') && ~overwrite
    error('%s already exists. Use build_closed_loop_model(true).', file);
end
if bdIsLoaded(mdl), close_system(mdl, 0); end
copyfile(fullfile(simdir, 'pendubot_plant.slx'), file);
open_system(file);

% Controller replaces the constant torque
delete_line(mdl, 'tau_cmd/1', 'Torque limit/1');
delete_block([mdl '/tau_cmd']);
add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function', [mdl '/Controller'], ...
    'FunctionName', 'sfun_pendubot_controller', 'Parameters', 'p, c', 'Position', [-60 95 60 135]);
add_block('built-in/Demux', [mdl '/Split'], 'Outputs', '2', 'Position', [100 90 105 140]);
add_line(mdl, 'Plant/1', 'Controller/1', 'autorouting', 'on');
add_line(mdl, 'Controller/1', 'Split/1', 'autorouting', 'on');
add_line(mdl, 'Split/1', 'Torque limit/1', 'autorouting', 'on');

% Mode: sixth scope input and a log
set_param([mdl '/Scopes'], 'NumInputPorts', '6');
add_block('simulink/Sinks/To Workspace', [mdl '/mode_log'], 'VariableName', 'mode_log', ...
    'SaveFormat', 'Timeseries', 'Position', [180 300 260 325]);
add_line(mdl, 'Split/2', 'Scopes/6', 'autorouting', 'on');
add_line(mdl, 'Split/2', 'mode_log/1', 'autorouting', 'on');

% Disturbance: [0; d2] between 1.0 and 1.1 s
delete_line(mdl, 'Disturbance/1', 'Plant/2');
delete_block([mdl '/Disturbance']);
add_block('built-in/Constant', [mdl '/d1'], 'Value', '0', 'Position', [100 170 130 190]);
add_block('simulink/Sources/Step', [mdl '/Pulse on'],  'Time', '1.0', 'Before', '0', ...
    'After', 'd2', 'SampleTime', '0', 'Position', [60 210 90 240]);
add_block('simulink/Sources/Step', [mdl '/Pulse off'], 'Time', '1.1', 'Before', '0', ...
    'After', 'd2', 'SampleTime', '0', 'Position', [60 255 90 285]);
add_block('built-in/Sum', [mdl '/Pulse'], 'Inputs', '+-', 'Position', [130 215 150 280]);
add_block('built-in/Mux', [mdl '/taud'], 'Inputs', '2', 'Position', [230 165 235 255]);
add_line(mdl, 'Pulse on/1',  'Pulse/1', 'autorouting', 'on');
add_line(mdl, 'Pulse off/1', 'Pulse/2', 'autorouting', 'on');
add_line(mdl, 'd1/1',    'taud/1', 'autorouting', 'on');
add_line(mdl, 'Pulse/1', 'taud/2', 'autorouting', 'on');
add_line(mdl, 'taud/1',  'Plant/2', 'autorouting', 'on');

save_system(mdl);
fprintf('Built %s\n', file);
end
```

### `simulink/test_closed_loop.m`
```matlab
%TEST_CLOSED_LOOP  Swing-up and balance in Simulink, compared with plain MATLAB.
% Run build_closed_loop_model first. Saves two PNGs in ../results.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
%
% Pass limits below are test choices.

run(fullfile(fileparts(mfilename('fullpath')), 'init_pendubot.m'));
mdl    = 'pendubot_closed_loop';
outdir = fullfile(simdir, '..', 'results');
load_system(fullfile(simdir, [mdl '.slx']));
fprintf('Mass data: %s\n\n', p.massSource);

x0  = p.x0_hang;
out = sim(mdl, 'StopTime', '8');
t   = out.x_log.Time;
xs  = squeeze(out.x_log.Data);
if size(xs,2) ~= 4, xs = xs.'; end
tau  = out.tau_log.Data(:);
mode = out.mode_log.Data(:);
ang  = atan2(sin(xs(:,1:2)), cos(xs(:,1:2)))*180/pi;      % wrapped to +-180 deg
worst = max(abs(ang), [], 2);

% --- 1. Upright at the end ---
check('Final angle error [deg]', worst(end), 0.1);
% --- 2. Torque limit respected ---
check('Peak torque over the limit [N*m]', max(abs(tau)) - p.tauMax, 1e-9);
% --- 3. Ends in balance mode ---
check('Final mode is balance (0 = yes)', abs(mode(end) - 1), 0.5);

% --- 4. Same motion as plain MATLAB over the first second ---
% Short on purpose: swing-up is so sensitive that later motion can drift apart.
h = p.Ts;  n = round(1/h);  X = zeros(4, n+1);  X(:,1) = x0;  m = 0;
for k = 1:n
    [u, m] = hybrid_controller(X(:,k), m, p, c);
    f  = @(s) pendubot_dynamics(s, u, p);
    k1 = f(X(:,k));  k2 = f(X(:,k) + h/2*k1);  k3 = f(X(:,k) + h/2*k2);  k4 = f(X(:,k) + h*k3);
    X(:,k+1) = X(:,k) + h/6*(k1 + 2*k2 + 2*k3 + k4);
end
check('Simulink vs MATLAB, first 1 s [rad]', max(max(abs(xs(1:n+1,1:2) - X(1:2,:).'))), 1e-3);

last = find(worst > 2, 1, 'last');                        % 2 deg band is a test choice
if last < numel(t)
    fprintf('      Inside 2 deg from t = %.2f s, mode switches %d\n', t(last+1), sum(abs(diff(mode))));
end

% --- Figures ---
fig = figure('Color', 'w');
subplot(3,1,1); plot(t, ang(:,1), '.', t, ang(:,2), '.', 'MarkerSize', 3); grid on;
ylabel('Angle [deg]'); legend('q1', 'q2'); title('Simulink swing-up and balance from hanging');
subplot(3,1,2); plot(out.tau_log.Time, tau, 'LineWidth', 1); grid on; ylabel('Torque [N m]');
subplot(3,1,3); stairs(out.mode_log.Time, mode, 'LineWidth', 1.2); grid on; ylim([-0.1 1.1]);
ylabel('Mode'); xlabel('Time [s]');
print(fig, fullfile(outdir, 'swingup_simulink.png'), '-dpng', '-r150');
print(['-s' mdl], '-dpng', '-r150', fullfile(outdir, 'simulink_closed_loop.png'));

function check(name, value, limit)
    if value < limit, r = 'PASS'; else, r = 'FAIL'; end
    fprintf('%s  %s = %.3g (limit %.3g)\n', r, name, value, limit);
end
```

### `simulink/test_lqr_simulink.m`
```matlab
%TEST_LQR_SIMULINK  Section 4.3: the LQR balance and pulse tests in Simulink.
% Needs pendubot_closed_loop.slx. Saves ../results/lqr_simulink.png.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.

run(fullfile(fileparts(mfilename('fullpath')), 'init_pendubot.m'));
mdl = 'pendubot_closed_loop';
load_system(fullfile(simdir, [mdl '.slx']));
fprintf('Mass data: %s\n\n', p.massSource);

names  = {'5 deg start', 'Pulse'};
starts = {p.x0_balance, p.x0_upright};
pulses = [0 0.05];                                        % joint 2 pulse [N*m]
fig = figure('Color', 'w');
for i = 1:2
    x0 = starts{i};  d2 = pulses(i);
    out = sim(mdl, 'StopTime', '5');
    xs  = squeeze(out.x_log.Data);
    if size(xs,2) ~= 4, xs = xs.'; end
    ref = run_lqr(x0, 5, d2, c.K, p);                     % same test in plain MATLAB
    dmax = max(max(abs(xs(:,1:2) - ref.x(1:2,:).')))*180/pi;
    s = struct('t', ref.t, 'x', xs.', 'tau', out.tau_log.Data(:).', 'cpu', 0);
    m = run_metrics(s, 1.1*(d2 ~= 0));
    if dmax < 0.05 && ~isnan(m.settle), r = 'PASS'; else, r = 'FAIL'; end
    fprintf('%s  %s: differs from MATLAB by %.3g deg (limit 0.05), recovers in %.2f s\n', ...
        r, names{i}, dmax, m.recovery);
    fprintf('      Peak %.2f / %.2f deg, peak torque %.2f N*m\n', m.peak1, m.peak2, m.tauPeak);
    subplot(2,1,i); plot(ref.t, xs(:,1:2)*180/pi, 'LineWidth', 1.5); grid on;
    ylabel('Angle [deg]'); legend('q1', 'q2'); title(['Simulink LQR: ' names{i}]);
end
xlabel('Time [s]');
x0 = p.x0_balance;  d2 = 0;                               % back to the defaults
print(fig, fullfile(simdir, '..', 'results', 'lqr_simulink.png'), '-dpng', '-r150');
```

### `simulink/test_controllers_simulink.m`
```matlab
%TEST_CONTROLLERS_SIMULINK  Section 5: LQR, PID and fuzzy in the Simulink model.
% Needs pendubot_closed_loop.slx. Each run is compared with plain MATLAB.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.

run(fullfile(fileparts(mfilename('fullpath')), 'init_pendubot.m'));
mdl = 'pendubot_closed_loop';
load_system(fullfile(simdir, [mdl '.slx']));
fprintf('Mass data: %s\n\n', p.massSource);

kinds  = {'lqr', 'pid', 'fuzzy'};
tests  = {'5 deg start', 'Pulse', 'Swing-up'};
starts = {p.x0_balance, p.x0_upright, p.x0_hang};
pulses = [0 0.05 0];                                      % joint 2 pulse [N*m]
T      = [5 5 10];
for j = 1:3
    for i = 1:3
        c.kind = kinds{i};  x0 = starts{j};  d2 = pulses(j);
        out = sim(mdl, 'StopTime', num2str(T(j)));
        xs  = squeeze(out.x_log.Data);
        if size(xs,2) ~= 4, xs = xs.'; end
        ref = run_case(kinds{i}, x0, T(j), d2, p, p, c, true);
        n   = size(xs,1);
        if j == 3, n = round(1/p.Ts); end                 % swing-up: compare the first 1 s only
        dmax = max(max(abs(xs(1:n,1:2) - ref.x(1:2,1:n).')))*180/pi;
        s = struct('t', ref.t, 'x', xs.', 'tau', out.tau_log.Data(:).', 'cpu', 0);
        m = run_metrics(s, 1.1*(d2 ~= 0));
        if dmax < 0.05 && ~isnan(m.settle), r = 'PASS'; else, r = 'FAIL'; end
        fprintf('%s  %-11s %-5s settles in %5.2f s, differs from MATLAB by %.3g deg (limit 0.05)\n', ...
            r, tests{j}, kinds{i}, m.recovery, dmax);
    end
end
c.kind = 'lqr';  x0 = p.x0_balance;  d2 = 0;              % back to the defaults
```

### `simulink/test_nmpc_simulink.m`
```matlab
%TEST_NMPC_SIMULINK  Section 5.3: NMPC in the Simulink model. Takes a few minutes.
% Needs pendubot_closed_loop.slx. Each run is compared with plain MATLAB.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.

run(fullfile(fileparts(mfilename('fullpath')), 'init_pendubot.m'));
mdl = 'pendubot_closed_loop';
load_system(fullfile(simdir, [mdl '.slx']));
fprintf('Mass data: %s\n\n', p.massSource);

kinds  = {'nmpc'};
tests  = {'5 deg start', 'Pulse', 'Swing-up'};
starts = {p.x0_balance, p.x0_upright, p.x0_hang};
pulses = [0 0.05 0];                                      % joint 2 pulse [N*m]
T      = [3 3 4];
for j = 1:3
    for i = 1
        c.kind = kinds{i};  x0 = starts{j};  d2 = pulses(j);
        out = sim(mdl, 'StopTime', num2str(T(j)));
        xs  = squeeze(out.x_log.Data);
        if size(xs,2) ~= 4, xs = xs.'; end
        ref = run_case(kinds{i}, x0, T(j), d2, p, p, c, true);
        n   = size(xs,1);
        if j == 3, n = round(1/p.Ts); end                 % swing-up: compare the first 1 s only
        dmax = max(max(abs(xs(1:n,1:2) - ref.x(1:2,1:n).')))*180/pi;
        s = struct('t', ref.t, 'x', xs.', 'tau', out.tau_log.Data(:).', 'cpu', 0);
        m = run_metrics(s, 1.1*(d2 ~= 0));
        if dmax < 0.05 && ~isnan(m.settle), r = 'PASS'; else, r = 'FAIL'; end
        fprintf('%s  %-11s %-5s settles in %5.2f s, differs from MATLAB by %.3g deg (limit 0.05)\n', ...
            r, tests{j}, kinds{i}, m.recovery, dmax);
    end
end
c.kind = 'lqr';  x0 = p.x0_balance;  d2 = 0;              % back to the defaults
```
