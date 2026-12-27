# Pendubot

MATLAB and Simulink simulation of a Pendubot, a two-link arm with a motor at the shoulder and a free elbow. The arm swings up from hanging and balances upright. The goal is to compare PID, LQR, NMPC and fuzzy control on the same plant.

![Swing-up in Simulink](results/swingup_simulink.png)

[Watch the swing-up video](results/swingup_simulink.mp4)

## Status

| Part | Status |
|---|---|
| Equations of motion, plant, validation | Done |
| Simulink plant | Done |
| Swing-up with LQR balance | Done |
| LQR balance and disturbance tests | Done |
| PID and fuzzy | Done |
| NMPC | Written, being tested |
| Comparison and added-mass tests | Not started |

**Masses are not final.** Masses, centers of mass and inertias are solid-bar estimates until CAD values go in. The 3 N·m torque limit and shoulder friction are assumptions. A first-draft CAD model is in `cad/`. Its masses are also estimates, and `params.m` does not use them. See [the CAD notes](cad/CAD_NOTES.md).

## Run it

Needs MATLAB, Simulink and Control System Toolbox. Built in R2026b.

```matlab
cd matlab
validate_plant          % plant checks
check_swingup           % swing-up without Simulink
animate_pendubot(t, X, U, p, 'swingup')     % saves a video in results/
check_random_starts     % 20 random starts
check_lqr               % LQR design, balance and pulse tests
check_controllers       % LQR, PID and fuzzy side by side
check_nmpc              % NMPC against LQR, takes a few minutes

cd ../simulink
test_simulink_plant     % Simulink plant against ode45
test_closed_loop        % Simulink swing-up
test_lqr_simulink       % Simulink balance and pulse tests
test_controllers_simulink   % LQR, PID and fuzzy in Simulink
test_nmpc_simulink          % NMPC in Simulink
open_system('pendubot_closed_loop')
```

Run `init_pendubot` before opening a model by hand.

## Results so far

Simulation only, from MATLAB R2026b with the placeholder masses.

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

**LQR, PID and fuzzy** on the same tests, time to get back within 2 deg:

| Test | LQR | PID | Fuzzy |
|---|---|---|---|
| 5 deg start on link 1 | 0.87 s | 2.53 s | 0.91 s |
| Push on link 2, after it ends | 0.75 s | 2.04 s | 0.77 s |
| Swing-up from hanging, one run | 2.28 s | 5.39 s | 1.32 s |

One swing-up run is not a fair ranking, because the time depends on when the arm happens to come close to upright. The fuzzy controller uses the LQR gains to build its inputs.

![Push test, all three controllers](results/controllers_pulse.png)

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
| `cad/` | First-draft CAD model, STEP files and [notes](cad/CAD_NOTES.md) |
| `docs/derivation.md` | Equations of motion and linear model |
| `OUTLINE.md` | Short to-do list |
| `HANDOFF.md` | Full detail for continuing the work with an LLM |
