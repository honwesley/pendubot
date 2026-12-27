# Pendubot findings report

Last updated: December 27, 2026. Covers the plant model, the Simulink plant, swing-up and LQR. PID, fuzzy and NMPC results will be added as they are run.

## Summary

- **The simulated arm swings up from hanging and balances.** Both links stay within 2 deg of upright from 2.28 s, in both MATLAB and Simulink.
- **It also works from other starts.** All 20 random starts near hanging balanced, with a median of 2.35 s and a slowest run of 4.69 s.
- **Checking ahead before balancing fixed the switching.** From hanging, the controller went from 13 mode switches and 3.82 s to 1 switch and 2.28 s.
- **LQR holds the arm upright.** It settles from a 5 deg lean in 0.87 s and recovers 0.75 s after a push on link 2.
- **The model passed all its checks.** It conserves energy, and Simulink matches `ode45` to 3.98e-06 rad over a 2 s fall.

**These results are not final.** The masses, centers of mass and inertias are solid-bar placeholders, not CAD values. The 3 N·m torque limit and the friction are assumptions. Every number could change when real values go in. There is no hardware data yet.

Unless a section says otherwise, every result comes from Wesley's own runs in MATLAB and Simulink R2026b on December 27, 2026.

## 1. System and assumptions

The Pendubot is a two-link arm. A motor drives the shoulder (joint 1), and the elbow (joint 2) turns freely.

- `q1` is link 1's angle from vertically up. `q2` is link 2's angle relative to link 1.
- Positive is clockwise. Upright is all zeros, and hanging is `q1 = pi`.

| Parameter | Value used | Status |
|---|---|---|
| Link lengths | 0.2794 m (11 in) each | Design length |
| Link masses | 0.2433 kg each | **Placeholder**, solid 6061-T6 bar |
| Joint to center of mass | 0.1397 m each | **Placeholder**, half the length |
| Inertia about center of mass | 0.001583 kg·m² each | **Placeholder**, solid bar |
| Motor torque limit | 3 N·m | **Assumption**, not motor data |
| Shoulder friction | 0.002 N·m·s/rad | **Assumption** |
| Elbow friction | 0 | **Assumption** |
| Control rate | 1 kHz | Design target |

The 2 deg band, start angles, push size and pass limits in this report are test choices.

## 2. The plant code solves its equations correctly

This checks the math and the code. It does not show that the model matches a real arm.

| Check | Result | Limit |
|---|---|---|
| Acceleration at rest, upright and hanging | 9.21e-15 | 1e-10 |
| Energy drift over 10 s, no torque or friction | 1.43e-10 J | 1e-6 J |
| Work balance error over 5 s, with torque and friction | 4.41e-12 J | 1e-6 J |
| Released 0.01 rad from hanging, largest link 1 deviation | 0.01 rad | 0.05 rad |
| Released 0.01 rad from upright, largest link 1 deviation | 5.47 rad | Must exceed 1 rad |
| Largest energy increase during a free fall | 0 J | 1e-6 J |

Hanging is stable and upright is not, as expected. In the 10 s free fall, friction takes the energy from 1.3289 J down to 0.1687 J.

![Free fall from 5 deg](../results/val_fall.png)

*Free fall from 5 deg with no motor torque. Link 2 spins through several full turns, so angles beyond 360 deg are normal.*

More plots: [energy drift](../results/val_energy.png) and [small releases](../results/val_equilibria.png).

## 3. Simulink matches the equations

| Check | Result | Limit |
|---|---|---|
| Largest angle difference from `ode45`, 2 s fall | 3.98e-06 rad | 0.001 rad |
| Energy block difference | 0 J | 1e-9 J |
| Torque limit | Asked for 10 N·m, applied 3 N·m | 3 N·m |

![Simulink against ode45](../results/sim_vs_ode45.png)

*The Simulink and `ode45` curves lie on top of each other.*

The free motion is very sensitive to small differences, so this comparison is kept to 2 s.

## 4. Swing-up and balance

One controller pumps energy into the arm until it is near upright, then LQR takes over to balance it.

### From hanging

| Result | First switching rule | Current rule |
|---|---|---|
| Both links stay within 2 deg from | 3.82 s | **2.28 s** |
| Mode switches | 13 | **1** |
| Final angle error, 8 s run | 2.58e-07 deg | 6.92e-10 deg |

Both columns are Simulink runs. Plain MATLAB gives the same 2.28 s and 1 switch with the current rule, and the two match exactly over the first second.

**Why the first rule struggled:** it switched to balancing whenever the arm looked close to upright, even when LQR could not hold it. The arm fell out and had to try again.

**The fix:** before switching, the controller now simulates LQR 0.4 s ahead with the torque limit applied. It switches only if LQR would hold the arm.

![First switching rule](figures/swingup_first_rule.png)

*First rule: the mode flips between swing-up (0) and balance (1) 13 times.*

![Current switching rule](../results/swingup_simulink.png)

*Current rule: one switch, and the arm stays up. [Watch the video](../results/swingup_simulink.mp4).*

The motor reaches the assumed 3 N·m limit during swing-up. A different real limit could therefore change this result.

### From 20 random starts near hanging

| Result | Value |
|---|---|
| Balanced | 20 of 20 |
| Median time to stay within 2 deg | 2.35 s |
| Slowest | 4.69 s |
| Average mode switches | 1.4 |

Sixteen runs needed 1 switch and four needed 3. Each start was within about 17 deg of hanging on both angles, with speeds up to 1 rad/s.

![Random starts](../results/random_starts.png)

### The fix gives cleaner catches, not faster ones on average

A larger comparison used 400 random starts in **a separate Python copy of the model, not MATLAB**:

| Rule | Balanced | Median time | Average switches |
|---|---|---|---|
| First | 400 of 400 | 2.14 s | 8.5 |
| Current | 400 of 400 | 2.29 s | 1.2 |

The current rule was slightly slower at the median but switched far less. The drop from 3.82 s to 2.28 s is one start, so it should not be quoted as a typical speedup.

## 5. LQR balance

### Stability

| | Real parts of eigenvalues |
|---|---|
| No control | -13.675, -5.086, 5.055, 13.525 |
| With LQR | -172.782, -6.030, -6.030, -3.853 |

Two positive values without control mean the arm falls by itself. With LQR all are negative, so upright is stable for small angles. The linear model matches a numerical derivative of the full model to 2.63e-10, and the arm is controllable from the shoulder motor alone.

The gain is `K = [-29.311 -25.212 -6.466 -3.422]`, from `Q = diag([10 40 1 1])` and `R = 2`.

### Balance and push tests

| Test | Back within 2 deg | Peak, link 1 / link 2 | Peak torque | RMS torque, 5 s |
|---|---|---|---|---|
| Start 5 deg off on link 1 | 0.87 s | 10.40 / 12.55 deg | 2.56 N·m | 0.088 N·m |
| 0.05 N·m push on joint 2 for 0.1 s | 0.75 s after the push ends | 6.95 / 10.23 deg | 0.27 N·m | 0.057 N·m |

Simulink gives the same peaks and times. Its angles differ from MATLAB's by 0 deg in the first test and at most 0.0151 deg in the second.

- **Link 1 leans further before it recovers.** From 5 deg it first moves out to 10.40 deg, because the motor has to move link 1 to bring link 2 back.
- **A 5 deg lean already uses most of the motor.** Its 2.56 N·m peak is 85% of the assumed limit, though only for an instant.

![LQR from 5 deg](../results/lqr_balance.png)

![LQR after a push](../results/lqr_pulse.png)

The same tests in Simulink are in [this figure](../results/lqr_simulink.png).

### Choosing the LQR weights

| Choice | Q diagonal | R | Settles from 5 deg | Link 2 peak after push | RMS torque, 5 deg | Largest lean it recovers from |
|---|---|---|---|---|---|---|
| **Current** | 10, 40, 1, 1 | 2 | 0.87 s | 10.23 deg | 0.088 N·m | 25 deg |
| Less torque | 10, 40, 1, 1 | 8 | 0.86 s | 10.84 deg | 0.077 N·m | 24 deg |
| More torque | 10, 40, 1, 1 | 0.5 | 0.87 s | 9.92 deg | 0.102 N·m | 26 deg |
| Tighter angles | 40, 160, 1, 1 | 2 | **0.69 s** | 10.43 deg | 0.110 N·m | 20 deg |
| More damping | 10, 40, 4, 4 | 2 | 1.23 s | 9.93 deg | 0.095 N·m | **29 deg** |

Speed trades against safety margin. Tighter angles settle fastest but recover from the smallest lean, and more damping does the opposite. Changing `R` alone has a much smaller effect on both. The current weights stay because they sit in the middle.

The largest lean was tested on link 1 in 1 deg steps, starting from rest with link 2 in line.

## 6. Early PID and fuzzy numbers, not from MATLAB

**These came from Octave with the placeholder masses.** They are a preview and will be replaced by MATLAB results.

| Test | LQR | PID | Fuzzy |
|---|---|---|---|
| Settles from 5 deg | 0.87 s | 2.53 s | 0.91 s |
| Recovers after the push | 0.75 s | 2.04 s | 0.77 s |
| Swing-up from hanging | 2.28 s | 5.39 s | 1.32 s |

- **PID looks slower to settle**, because its integral term fades slowly.
- **The portfolio demo's fuzzy controller is really LQR.** Near upright its math reduces to the same control law, so comparing the two would show nothing. The fuzzy controller here uses different rules, though it still builds on the LQR gains.
- **One swing-up run is not a fair ranking.** The time depends on when the arm happens to come close to upright, so this needs many random starts.

## 7. What is still open

| Item | Why it matters |
|---|---|
| CAD masses, centers of mass and inertias | Every result here uses placeholders |
| Real motor torque limit | Swing-up reaches the assumed limit |
| PID and fuzzy in MATLAB and Simulink | Only Octave numbers so far |
| NMPC | Not run yet |
| Same tests for all four controllers | This is the project's main comparison |
| Added-mass tests | Shows how each controller copes with a wrong model |

## Update log

| Date | Added |
|---|---|
| December 27, 2026 | First version: plant, Simulink plant, swing-up, switching fix, LQR, early Octave numbers for PID and fuzzy |
