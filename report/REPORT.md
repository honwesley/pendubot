# Pendubot findings report

This project is simulation and modeling only. Last updated: December 27, 2026. Covers the plant model, the Simulink plant, swing-up, all four balance controllers (LQR, PID, fuzzy and NMPC), tests with an unknown mass, and the first CAD draft.

## Summary

- **The simulated arm swings up from hanging and balances.** Both links stay within 2 deg of upright from 2.28 s, in both MATLAB and Simulink.
- **It also works from other starts.** All 20 random starts near hanging balanced, with a median of 2.35 s and a slowest run of 4.69 s.
- **Checking ahead before balancing fixed the switching.** From hanging, the controller went from 13 mode switches and 3.82 s to 1 switch and 2.28 s.
- **LQR holds the arm upright.** It settles from a 5 deg lean in 0.87 s and recovers 0.75 s after a push on link 2.
- **LQR and fuzzy perform almost the same near upright, and PID is slower.** From a 5 deg lean they settle in 0.87 s, 0.91 s and 2.53 s.
- **NMPC balances from the most starts.** It balanced 80 of 100 starts near upright, against 75 for PID and 72 each for LQR and fuzzy. It also recovers from a 32 deg lean, where LQR falls.
- **Swing-up is reliable with all four.** From 50 starts near hanging, LQR, PID and fuzzy balanced all 50 and NMPC balanced 49. PID took about twice as long as the others.
- **NMPC's lead depends on a correct model.** With 0.1 kg or more of unknown mass on link 2, PID balances from as many starts as NMPC or more. Every controller balances from fewer starts as the unknown mass grows.
- **NMPC usually finishes on time, but not always.** Its median solve took 1.3 ms against a 10 ms deadline. The slowest was 46.6 ms in one run, 10.5 ms in another and 6.2 ms in a third.
- **The CAD draft is heavier than the simulated arm.** It estimates 0.58 kg and 0.34 kg for the two links, against 0.24 kg each in the simulation.
- **The model passed all its checks.** It conserves energy, and Simulink matches `ode45` to 3.98e-06 rad over a 2 s fall.

**These results describe an assumed arm.** The masses, centers of mass and inertias are solid-bar estimates, not values from the CAD draft. The 3 N·m torque limit and the friction are also assumptions. Different values would change the numbers.

Unless a section says otherwise, every result comes from Wesley's own runs in MATLAB and Simulink R2026b on December 27, 2026.

## 1. System and assumptions

The Pendubot is a two-link arm. A motor drives the shoulder (joint 1), and the elbow (joint 2) turns freely.

- `q1` is link 1's angle from vertically up. `q2` is link 2's angle relative to link 1.
- Positive is clockwise. Upright is all zeros, and hanging is `q1 = pi`.

| Parameter | Value used | Status |
|---|---|---|
| Link lengths | 0.2794 m (11 in) each | Design length |
| Link masses | 0.2433 kg each | **Assumption**, solid 6061-T6 bar |
| Joint to center of mass | 0.1397 m each | **Assumption**, half the length |
| Inertia about center of mass | 0.001583 kg·m² each | **Assumption**, solid bar |
| Motor torque limit | 3 N·m | **Assumption** |
| Shoulder friction | 0.002 N·m·s/rad | **Assumption** |
| Elbow friction | 0 | **Assumption** |
| Control rate | 1 kHz | Design target |

The 2 deg band, start angles, push size and pass limits in this report are test choices.

## 2. The plant code solves its equations correctly

This checks the math and the code. It does not test whether the assumed parameters are realistic.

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

The motor reaches the assumed 3 N·m limit during swing-up. A different limit could therefore change this result.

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

The same tests in Simulink are in [this figure](../results/lqr_simulink.png). There are also videos of [the lean](../results/lqr_lean.mp4) and [the push](../results/lqr_push.mp4).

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

## 6. The four controllers compared

All four use the same swing-up, torque limit and switching logic. Only the balance controller changes. The 0.4 s look-ahead uses whichever controller is active, except that NMPC uses LQR's look-ahead to save time.

- **LQR** is the controller from section 5.
- **PID** uses PID on link 1's angle and PD on link 2's absolute angle, added into one motor torque. PID on link 1 alone cannot hold up link 2.
- **Fuzzy** uses 25 rules on a combined angle error and a combined rate error. Both errors are built from the LQR gains.
- **NMPC** predicts 0.4 s ahead with the full nonlinear model and the torque limit, and makes a new plan every 10 ms. It adds a correction to the LQR torque, and uses the same `Q` and `R`.

### The three standard tests

| Test | Result | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|---|
| **5 deg start** | Back within 2 deg | **0.87 s** | 2.53 s | 0.91 s | **0.87 s** |
| | Peak, link 1 / link 2 | 10.40 / 12.55 deg | 10.70 / 12.71 deg | 10.28 / 12.24 deg | 10.43 / 12.57 deg |
| | Peak / RMS torque | 2.56 / 0.088 N·m | 2.49 / 0.090 N·m | 3.00 / 0.091 N·m | 2.34 / 0.085 N·m |
| **Push** | Back within 2 deg, after it ends | **0.75 s** | 2.04 s | 0.77 s | **0.75 s** |
| | Peak, link 1 / link 2 | 6.95 / 10.23 deg | 7.67 / 10.41 deg | 6.87 / 10.10 deg | 6.99 / 10.26 deg |
| | Peak / RMS torque | 0.27 / 0.057 N·m | 0.24 / 0.063 N·m | 0.27 / 0.057 N·m | 0.26 / 0.057 N·m |
| **Swing-up from hanging** | Back within 2 deg | 2.28 s | 5.39 s | **1.32 s** | 2.01 s |
| | Peak / RMS torque | 3.00 / 0.528 N·m | 3.00 / 0.533 N·m | 3.00 / 0.385 N·m | 3.00 / 0.513 N·m |

RMS torque is over the full run, which is 5 s for the first two tests and 10 s for swing-up.

Simulink gives the same settling times in all twelve runs. Its angles stay within 0.0153 deg of MATLAB's. For swing-up, that angle comparison covers only the first second.

### What this shows

- **LQR and fuzzy are nearly tied near upright.** That is expected, because the fuzzy controller is built from the LQR gains. It is not an independent design.
- **NMPC matches LQR for small motions.** That is also expected, because both use the same cost and LQR is already the best answer when the arm stays near upright and the torque limit is not reached.
- **PID is slower because it overshoots.** From the 5 deg start it swings 2.86 deg past upright, then creeps back as its integral term fades. It is still 0.48 deg off on average over the last second, while the others are at almost zero.
- **Fuzzy reaches the 3 N·m limit from only a 5 deg lean.** LQR peaks at 2.56 N·m and PID at 2.49 N·m, so fuzzy has the least torque to spare at the start.
- **One swing-up run is not a ranking.** Fuzzy took over at about 0.4 s, while LQR and PID took over on a later pass at about 0.7 s. The next section uses many starts instead.

![5 deg start](../results/controllers_balance.png)

![Push on joint 2](../results/controllers_pulse.png)

![Swing-up from hanging](../results/controllers_swingup.png)

### Many starts

Every controller got the same starts, spread evenly over a range:

- **Balance only:** 100 starts within 30 deg of upright on each joint and up to 1 rad/s, 5 s each.
- **Swing-up:** 50 starts within about 17 deg of hanging on each joint and up to 1 rad/s, 10 s each.

| Test | Result | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|---|
| **Balance only** | Balanced | 72 of 100 | 75 of 100 | 72 of 100 | **80 of 100** |
| | Median / slowest time | 1.06 / 1.35 s | 3.30 / 4.42 s | 1.08 / 1.27 s | 1.05 / 1.48 s |
| | Median RMS torque | 0.178 N·m | 0.196 N·m | 0.180 N·m | 0.190 N·m |
| **Swing-up** | Balanced | **50 of 50** | **50 of 50** | **50 of 50** | 49 of 50 |
| | Median / slowest time | 2.32 / 5.55 s | 5.06 / 8.23 s | 2.70 / 6.35 s | 2.53 / 5.19 s |
| | Median RMS torque | 0.649 N·m | 0.495 N·m | 0.818 N·m | 0.844 N·m |

A run counts as balanced if both links stay within 2 deg for at least the last 0.5 s. **Times and torques cover only the starts each controller balanced**, so the columns do not cover the same set of runs.

![Share of starts balanced over time](../results/comparison_starts.png)

![Which balance starts worked](../results/comparison_region.png)

*Each mark is one balance start. The starting speeds also differ, which is why failures and successes sit close together.*

- **NMPC recovers from the most starts near upright.** It balanced every start that any other controller did, plus 5 that none of them could. Nobody balanced the other 20.
- **NMPC does not use more torque for balancing.** Its 0.190 N·m median is higher than LQR's only because it includes harder starts. On the 71 starts that all four balanced, NMPC used the least: 0.162 N·m, against 0.178 for LQR, 0.175 for PID and 0.174 for fuzzy.
- **Fuzzy and NMPC usually swing up faster than LQR, although their medians look slower.** On the 49 starts that all four balanced, NMPC beat LQR in 45, typically by 0.33 s. Fuzzy beat LQR in 41, typically by 0.53 s. The medians mislead because LQR's times fall into two groups with a gap right at the middle.
- **PID is the slowest but uses the least torque in swing-up.** It was slower than LQR on all 49 of those starts, typically by 3.0 s.
- **NMPC failed one swing-up that the other three balanced, because it ran out of time.** It caught the arm very early, lost it, and only got another good approach near the end. It then settled at 9.77 s, too late to hold for 0.5 s before the 10 s run ended. This explanation comes from **a separate C++ copy of the model, not MATLAB**.

**The 90 deg rule affects NMPC's score.** In balance-only tests the motor switches off once link 1 passes 90 deg, and that counts as a fall. Without this rule, NMPC balanced 99 of 100, because it could swing the arm down and around and catch it again. The other three did not change. Those numbers come from **a separate copy of the model, not MATLAB**.

### NMPC recovers from larger leans

| Start on link 1 | LQR | NMPC |
|---|---|---|
| 20 deg | 1.19 s | 1.15 s |
| 25 deg | 1.31 s | **1.04 s** |
| 28 deg | Did not settle | **1.08 s** |
| 32 deg | Did not settle | **0.85 s** |
| 36 deg | Did not settle | Did not settle |

Times are until both links stay within 2 deg, in 2.5 s runs. NMPC's limit is somewhere between 32 and 36 deg, against 25 deg for LQR. It does better because it plans around the torque limit, while LQR ignores it.

**What happens from 32 deg:**

- **LQR** hits the 3 N·m limit immediately and cannot catch the arm. Link 1 passes horizontal at 0.13 s.
- **NMPC** lets link 1 swing out to about 65 deg, then brings both links back.

![LQR and NMPC from 32 deg](../results/nmpc_vs_lqr.png)

*From 32 deg, LQR falls and NMPC balances. The LQR trace stops when the motor switches off.*

An earlier LQR plot and video of this start showed link 1 spinning. That spinning meant nothing, because the test left the motor on after the arm had fallen. The motor now switches off once link 1 passes 90 deg in balance-only tests. LQR still falls and NMPC still recovers. Videos: [LQR](../results/lqr_lean32.mp4) and [NMPC](../results/nmpc_lean32.mp4).

### NMPC usually meets its deadline, but not always

A new plan is due every 10 ms. These are the solve times on Wesley's computer:

| Run | Median | Slowest |
|---|---|---|
| 5 deg and push tests, first run | 1.3 ms | 46.6 ms |
| 5 deg and push tests, second run | 1.3 ms | 10.5 ms |
| 100 balance starts | 1.3 ms | 6.2 ms |

- **The slowest time changes a lot between runs of the same test.** That suggests the computer causes the spikes more than the problem does, but this was not tested.
- **The simulation hides late plans.** It waits for each solve, so a late plan never affects the motion.
- **Swing-up solves were not timed.**

### Unknown mass on link 2

This test adds a mass at the tip of link 2 without telling the controllers. The swing-up energy target, the check before balancing and NMPC's predictions all still use the original arm, so they are all slightly wrong. For scale, link 2 itself is 0.243 kg.

Each controller got 50 starts near upright and 20 near hanging, from the same ranges and with the same run lengths and pass rule as before.

**Balance only, starts balanced out of 50:**

| Unknown mass | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|
| 0 kg | 35 | 36 | 35 | **39** |
| 0.05 kg | 30 | 32 | 29 | **35** |
| 0.1 kg | 26 | **30** | 26 | 29 |
| 0.2 kg | 22 | **26** | 22 | 25 |
| 0.4 kg | 16 | **22** | 16 | 16 |

**Swing-up, starts balanced out of 20:**

| Unknown mass | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|
| 0 kg | **20** | **20** | **20** | 19 |
| 0.05 kg | **20** | 18 | **20** | **20** |
| 0.1 kg | 17 | **19** | 18 | 17 |
| 0.2 kg | 9 | **12** | 5 | 11 |
| 0.4 kg | 6 | 14 | 5 | **17** |

![Starts balanced with an unknown mass](../results/added_mass.png)

*Share of starts balanced as the unknown mass grows. In the left plot, LQR and fuzzy overlap from 0.1 kg.*

- **Every controller balances from fewer starts as the mass grows.** At 0.4 kg, PID keeps 22 of its 36 and the others keep 16.
- **NMPC loses its lead.** It is ahead up to 0.05 kg, about level with PID at 0.1 and 0.2 kg, and level with LQR and fuzzy at 0.4 kg.
- **PID holds up best at 0.4 kg.** It balanced every start that the others did, plus 6 more.
- **Swing-up copes with a small error, not a large one.** All four balanced at least 17 of 20 up to 0.1 kg, but only 5 to 12 at 0.2 kg.
- **NMPC's swing-ups go back up at 0.4 kg, from 11 to 17.** PID's also rise, from 12 to 14. The cause is not known yet.

**Small differences in the swing-up counts may be chance.** There are only 20 starts per mass, and which ones work changes a lot: at 0.2 kg, not one start balanced with all four controllers. The gap at 0.4 kg is clearer, with NMPC and PID at 17 and 14 against 6 and 5 for LQR and fuzzy.

**Push on joint 2, recovery time / peak of link 2.** Every run recovered.

| Unknown mass | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|
| 0 kg | 0.75 s / 10.23 deg | 2.04 s / 10.41 deg | 0.77 s / 10.10 deg | 0.75 s / 10.26 deg |
| 0.05 kg | 0.62 s / 7.54 deg | 0.69 s / 7.56 deg | 0.64 s / 7.37 deg | 0.62 s / 7.59 deg |
| 0.1 kg | 0.51 s / 6.07 deg | 0.61 s / 5.99 deg | 0.53 s / 5.87 deg | 0.51 s / 6.13 deg |
| 0.2 kg | 0.38 s / 4.51 deg | 0.50 s / 4.32 deg | 0.38 s / 4.27 deg | 0.38 s / 4.59 deg |
| 0.4 kg | 0.22 s / 3.22 deg | 0.33 s / 2.93 deg | 0.21 s / 2.91 deg | 0.22 s / 3.31 deg |

**The push test gets easier with more mass, so it says little about robustness.** The push stays the same size while the arm gets heavier, so the arm moves less and settles sooner.

### Limits of this comparison

- **The PID gains are fixed numbers from the portfolio demo.** Better tuning might close the gap. They would also need retuning if the masses change, while the other three update automatically.
- **The portfolio demo's fuzzy controller was not used.** Near upright its math reduces to exactly the LQR law, so comparing the two would show nothing. The version here uses different rules.

## 7. First CAD draft

A first solid model of the arm, motor, encoders and stand now opens in Onshape, and both joints swing.

![CAD draft](../cad/images/pose.png)

The link width, thickness and 11 in length are design values. The motor, encoders, coupling, elbow bearings and stand are assumed.

**The simulation does not use the CAD masses.** They are estimates from handbook densities:

| | Mass | Joint to center of mass | Inertia about center of mass |
|---|---|---|---|
| Used in the simulation, each link | 0.2433 kg | 0.1397 m | 0.001583 kg·m² |
| CAD estimate, link 1 with attached parts | 0.5765 kg | 0.1467 m | 0.008302 kg·m² |
| CAD estimate, link 2 with attached parts | 0.3449 kg | 0.1051 m | 0.003331 kg·m² |

- **Link 1 is more than twice as heavy as in the simulation**, mainly because it carries encoder 2 and the joint hardware.
- **There would be less torque to spare.** Holding the arm straight out sideways would take about 2.1 N·m, against 1.3 N·m with the simulated masses. That is about 70% of the assumed 3 N·m limit.

Using these masses in the simulation would mean rerunning every controller test. Details are in [the CAD notes](../cad/CAD_NOTES.md).

## 8. What is still open

| Item | Why it matters |
|---|---|
| Find out why NMPC's swing-ups go back up at 0.4 kg | LQR's and fuzzy's do not |
| Sensor noise, motor and encoder models, friction and delay tests | Shows how the controllers cope with a less ideal arm |
| Rerun with the CAD draft masses | Shows how much the results depend on the assumed masses |

## Update log

| Date | Added |
|---|---|
| December 27, 2026 | First version: plant, Simulink plant, swing-up, switching fix, LQR, early Octave numbers for PID and fuzzy |
| December 27, 2026 | PID and fuzzy results from MATLAB and Simulink, replacing the Octave preview |
| December 27, 2026 | NMPC results from MATLAB and Simulink, and the first CAD draft |
| December 27, 2026 | Made the report simulation-only, explained the 32 deg LQR fall, and added a LaTeX version |
| December 27, 2026 | Four-controller comparison over 150 starts, equal-length NMPC runs, and new NMPC solve times |
| December 27, 2026 | Tests with an unknown mass on link 2, and why NMPC missed one swing-up |
