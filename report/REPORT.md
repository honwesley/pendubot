# Pendubot findings report

**Wesley Hon and Joyce Xu**

This project is simulation and modeling only. Last updated: December 29, 2026. Covers the plant model, the Simulink plant, swing-up, all four balance controllers (LQR, PID, fuzzy and NMPC), tests with an unknown mass, the first CAD draft, the controller board design, the realistic simulation, the automatic tests and app, a learned controller, and tuned gains. Nothing was built.

## 1. Summary

- **The simulated arm swings up from hanging and balances.** With LQR, both links stay within 2 deg of upright from 2.27 s, in both MATLAB and Simulink.
- **The elbow now has friction, and the swing-up is gentler.** Before, link 2 could spin around many times, which does not look like a real arm. Both changes were made on December 28, and the results were run again (section 6).
- **It also works from other starts.** All 20 random starts near hanging balanced, with a median of 2.03 s and a slowest run of 2.54 s.
- **Checking ahead before balancing fixed the switching.** In the first version, the controller went from 13 mode switches and 3.82 s to 1 switch and 2.28 s. It still needs only 1 switch with the new gains.
- **LQR holds the arm upright.** It settles from a 5 deg lean in 0.88 s and recovers 0.76 s after a push on link 2.
- **LQR and fuzzy perform almost the same near upright, and PID is slower.** From a 5 deg lean they settle in 0.88 s, 0.92 s and 2.47 s.
- **Of the four designed controllers, NMPC balances from the most starts.** It balanced 76 of 100 starts near upright, against 70 for PID, 68 for fuzzy and 67 for LQR. It also recovers from a 30 deg lean, where the others fall.
- **Swing-up is reliable with all four.** Each one balanced from all 50 starts near hanging. NMPC is the fastest, with a median of 1.44 s, and PID the slowest, with 5.34 s.
- **NMPC's lead depends on a correct model.** With 0.2 kg or more of unknown mass on link 2, PID balances from the most starts. Every controller balances from fewer starts as the unknown mass grows.
- **The gentler swing-up copes worse with a heavy unknown mass.** With 0.2 kg on the tip, only 6, 1, 4 and 1 of 20 swing-ups work for LQR, PID, fuzzy and NMPC. With the old gains it was 9, 12, 5 and 11.
- **NMPC finished every plan on time in the newest runs, but not in all earlier ones.** Its median solve takes 1.3 ms against a 10 ms deadline. The slowest was 5.4 ms in the newest runs and 46.6 ms in an earlier one.
- **The CAD draft is heavier than the simulated arm.** It estimates 0.58 kg and 0.34 kg for the two links, against 0.24 kg each in the simulation.
- **A controller board has been designed, but not built or tested.** It drives the motor and reads both encoders, and it passed KiCad's rule checks with 0 errors. Section 11 lists what those checks do not show.
- **The main checks run automatically.** All 21 pass with the new model, both in Wesley's MATLAB and on GitHub. A fresh download from GitHub also ran all 23 scripts without errors. A MATLAB app with sliders gives exactly the same results as the scripts (section 13).
- **All four controllers still work in a more realistic simulation.** With noise, encoder steps, a motor model, delay and friction all on, NMPC balances from 71 of 100 starts, PID 70, and LQR and fuzzy 66 each. Of the 200 swing-ups, 199 work. One fuzzy run stays up but does not settle (section 12).
- **Swing-up needs a fairly accurate model.** With every arm parameter wrong by up to 10 percent, at least 90 of 100 swing-ups work. At 30 percent it is 76 to 91, while balancing hardly changes (section 12).
- **Estimating the speeds well matters.** The controllers tolerate twice as much sensor noise with a Kalman filter as with a simple filter.
- **The model passed all its checks.** It conserves energy, and Simulink matches `ode45` to 1.29e-7 rad over a 2 s fall.
- **Every version of the model agrees.** The same swing-up in MATLAB, Simulink, Simscape, MuJoCo and C matches to 0.006 s from the same start (section 19). MuJoCo also matches the MATLAB accelerations in all 1,000 random states. It ran in the cloud with Joyce's C version of the controllers (section 14).
- **The controllers also work in C.** They match the MATLAB torques and run correctly on an emulated version of the board's chip. NMPC is too slow there for a 1 ms step. All six computer tests passed in MATLAB with the new gains (section 18).
- **The links look strong enough.** The highest stress estimated in link 1 is 8.2 MPa, about 29 times below the yield strength of the aluminum. The largest pull and elbow force come from a fall with the motor off, not from a controller. Impacts, screw contact and fatigue are not included (section 15).
- **A learned controller did best in the ideal tests and with every realistic effect on.** A small network trained by reinforcement learning balanced from all 150 starts in both cases, in each of three trainings. It handles a late torque and a different arm worse than the others when balancing (section 16).
- **Tuning makes all four faster, and PID the most.** The median swing-up drops from 5.34 to 1.46 s for PID and from 1.44 to 1.00 s for NMPC. The costs are slower worst runs for LQR and fuzzy, and NMPC copes worse with a late torque (section 17).

**These results describe an assumed arm.** The masses, centers of mass and inertias are solid-bar estimates, not values from the CAD draft. The 3 N·m torque limit and the friction are also assumptions. Different values would change the numbers.

Unless a section says otherwise, every result comes from Wesley's own runs in MATLAB and Simulink R2026b, made with the new friction and gains on December 28, 2026.

## 2. System and assumptions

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
| Elbow friction | 0.0014 N·m·s/rad | **Assumption**, see section 6 |
| Control rate | 1 kHz | Design target |

The masses, lengths and inertias combine into five constants that the equations use. Each comes from the assumed values above.

**Constants computed from the parameters:**

| Constant | Definition | Value |
|---|---|---|
| $`a`$ | $`I_1 + m_1r_1^2 + m_2l_1^2`$ | 0.025329 kg·m² |
| $`d`$ | $`I_2 + m_2r_2^2`$ | 0.006332 kg·m² |
| $`h`$ | $`m_2l_1r_2`$ | 0.009498 kg·m² |
| $`p`$ | $`(m_1r_1+m_2l_1)g`$ | 1.0005 N·m |
| $`s`$ | $`m_2r_2g`$ | 0.3335 N·m |
| $`E_\mathrm{top}`$ | $`p+s`$, the energy at rest upright | 1.3340 J |

The model assumes rigid links, motion in one plane, ideal joints and a motor that delivers the commanded torque up to its limit. It leaves out backlash, link bending, dry friction, motor electronics, sensor noise and time delay. Section 12 adds the last four of these.

The 2 deg band, start angles, push size and pass limits in this report are test choices.

## 3. Equations of motion

The derivation follows Wesley's modeling notes and was checked with a symbolic solver.

### Positions and speeds

The centers of mass are at

```math
x_{c1} = r_1\sin q_1,\qquad y_{c1} = r_1\cos q_1
```

```math
x_{c2} = l_1\sin q_1 + r_2\sin(q_1+q_2),\qquad y_{c2} = l_1\cos q_1 + r_2\cos(q_1+q_2)
```

Differentiating and squaring gives their speeds:

```math
v_{c1}^2 = r_1^2\dot q_1^2
```

```math
v_{c2}^2 = l_1^2\dot q_1^2 + r_2^2(\dot q_1+\dot q_2)^2 + 2l_1r_2\cos q_2\,\dot q_1(\dot q_1+\dot q_2)
```

The $`\cos q_2`$ term is what couples the two links.

### Energy

Each link has moving and spinning energy. Link 2 spins at $`\dot q_1+\dot q_2`$, because $`q_2`$ is relative to link 1:

```math
T = \tfrac12 m_1v_{c1}^2 + \tfrac12 I_1\dot q_1^2 + \tfrac12 m_2v_{c2}^2 + \tfrac12 I_2(\dot q_1+\dot q_2)^2
```

With the constants $`a`$, $`d`$, $`h`$, $`p`$ and $`s`$, the kinetic and potential energy become

```math
T = \tfrac12(a+d+2h\cos q_2)\dot q_1^2 + (d+h\cos q_2)\dot q_1\dot q_2 + \tfrac12 d\,\dot q_2^2
```

```math
V = p\cos q_1 + s\cos(q_1+q_2)
```

Potential energy is zero at the height of the motor shaft. At rest, the total is $`p+s`$ = 1.334 J upright and $`-(p+s)`$ hanging.

### Euler-Lagrange equations

With $`L=T-V`$, each joint satisfies

```math
\frac{d}{dt}\frac{\partial L}{\partial\dot q_i} - \frac{\partial L}{\partial q_i} = Q_i,\qquad Q = \begin{bmatrix}\tau\\0\end{bmatrix}
```

The zero is there because no motor acts on the elbow. For joint 1 this gives

```math
(a+d+2h\cos q_2)\ddot q_1 + (d+h\cos q_2)\ddot q_2 - h\sin q_2(2\dot q_1\dot q_2+\dot q_2^2) - p\sin q_1 - s\sin(q_1+q_2) = \tau
```

and for joint 2

```math
(d+h\cos q_2)\ddot q_1 + d\,\ddot q_2 + h\sin q_2\,\dot q_1^2 - s\sin(q_1+q_2) = 0
```

The motor can only move link 2 through the $`\ddot q_1`$ and $`\dot q_1^2`$ terms in the second equation.

### Matrix form

Adding viscous friction $`F=\mathrm{diag}(b_1,b_2)`$ and outside torques $`\tau_d=[d_1\;\,d_2]^T`$ on the joints gives the full model:

```math
M(q)\ddot q + C(q,\dot q)\dot q + G(q) + F\dot q = \begin{bmatrix}\tau\\0\end{bmatrix} + \tau_d
```

```math
M=\begin{bmatrix} a+d+2h\cos q_2 & d+h\cos q_2\\ d+h\cos q_2 & d\end{bmatrix}
```

```math
C=\begin{bmatrix} -h\sin q_2\,\dot q_2 & -h\sin q_2(\dot q_1+\dot q_2)\\ h\sin q_2\,\dot q_1 & 0\end{bmatrix},\qquad G=\begin{bmatrix} -p\sin q_1 - s\sin(q_1+q_2)\\ -s\sin(q_1+q_2)\end{bmatrix}
```

The energy of the arm changes only through the motor, friction and outside torques:

```math
\dot E = \tau\,\dot q_1 - b_1\dot q_1^2 - b_2\dot q_2^2 + d_1\dot q_1 + d_2\dot q_2
```

The energy and work checks in the plant section test exactly this. The full derivation is also in `docs/derivation.md`.

## 4. State-space representation

This section rewrites the equations of motion as first-order equations, which is the form that the simulation and the controllers use.

### State, input and output

```math
x = \begin{bmatrix}x_1\\x_2\\x_3\\x_4\end{bmatrix} = \begin{bmatrix}q_1\\q_2\\\dot q_1\\\dot q_2\end{bmatrix},\qquad u = \tau
```

There are four states and one input. The controllers here read all four states directly, with no sensor model.

### Nonlinear state space

Write the inertia entries as

```math
M_{11} = a+d+2h\cos x_2,\qquad M_{12} = d+h\cos x_2,\qquad M_{22} = d,\qquad \Delta = M_{11}M_{22}-M_{12}^2
```

and collect everything except the accelerations in two terms:

```math
w_1 = u + d_1 + h\sin x_2\,(2x_3x_4+x_4^2) + p\sin x_1 + s\sin(x_1+x_2) - b_1x_3
```

```math
w_2 = d_2 - h\sin x_2\,x_3^2 + s\sin(x_1+x_2) - b_2x_4
```

The nonlinear model is then

```math
\dot x = f(x,u,\tau_d) = \begin{bmatrix} x_3\\ x_4\\ (M_{22}w_1 - M_{12}w_2)/\Delta\\ (-M_{12}w_1 + M_{11}w_2)/\Delta\end{bmatrix}
```

Every simulation uses this full model, not the linear one. The code is `matlab/pendubot_dynamics.m`, which solves this as a linear system instead of writing out the inverse.

### Linear model about upright

Upright is an equilibrium at $`x=0`$, $`u=0`$. For small angles, $`\sin\theta\approx\theta`$ and $`\cos q_2\approx1`$, and products of speeds disappear. That leaves

```math
M_0\ddot q + F\dot q - K_g q = \begin{bmatrix}1\\0\end{bmatrix}u,\qquad M_0=\begin{bmatrix}a+d+2h & d+h\\ d+h & d\end{bmatrix},\qquad K_g=\begin{bmatrix}p+s & s\\ s & s\end{bmatrix}
```

Gravity enters with a minus sign, so it pushes the arm away from upright. In state-space form:

```math
\dot x = Ax + Bu,\qquad y = C_yx + D_yu
```

```math
A=\begin{bmatrix}0 & I\\ M_0^{-1}K_g & -M_0^{-1}F\end{bmatrix},\qquad B=\begin{bmatrix}0\\ M_0^{-1}\begin{bmatrix}1\\0\end{bmatrix}\end{bmatrix}
```

With $`\Delta_0 = \det M_0 = ad-h^2`$, the entries are

```math
A=\begin{bmatrix}0&0&1&0\\ 0&0&0&1\\ \dfrac{dp-hs}{\Delta_0} & \dfrac{-hs}{\Delta_0} & \dfrac{-d\,b_1}{\Delta_0} & \dfrac{(d+h)b_2}{\Delta_0}\\[2.2ex] \dfrac{(a+h)s-(d+h)p}{\Delta_0} & \dfrac{(a+h)s}{\Delta_0} & \dfrac{(d+h)b_1}{\Delta_0} & \dfrac{-(a+d+2h)b_2}{\Delta_0}\end{bmatrix},\qquad B=\begin{bmatrix}0\\0\\ \dfrac{d}{\Delta_0}\\[2.2ex] \dfrac{-(d+h)}{\Delta_0}\end{bmatrix}
```

### The matrices with numbers

With the assumed parameters, in SI units and radians:

```math
A=\begin{bmatrix}0&0&1&0\\0&0&0&1\\45.143&-45.143&-0.1805&0.3158\\-60.190&165.523&0.4512&-1.0107\end{bmatrix},\qquad B=\begin{bmatrix}0\\0\\90.241\\-225.602\end{bmatrix}
```

```math
C_y=\begin{bmatrix}1&0&0&0\\0&1&0&0\\0&0&1&0\\0&0&0&1\end{bmatrix},\qquad D_y=\begin{bmatrix}0\\0\\0\\0\end{bmatrix}
```

This $`C_y`$ outputs the full state, which is what the controllers use. If only the two angles were measured, $`C_y`$ would keep just its first two rows. $`D_y`$ is zero because the torque never changes an output instantly.

- **The signs in $`B`$ are opposite.** A positive motor torque speeds up link 1 one way and whips link 2 the other way, 2.5 times as hard. This is how one motor can balance both links.
- **The last column of $`A`$ comes from the elbow friction.** Its two bottom entries were zero in the first version, which had $`b_2=0`$.

**These numbers were computed in Python.** They use the values in `matlab/params.m` and the formulas in `matlab/pendubot_linearize.m`. They give the same open-loop eigenvalues and the same LQR gain as Wesley's MATLAB.

### Stability and controllability

- **Upright is unstable.** The eigenvalues of $`A`$ are $`-14.191`$, $`-5.088`$, $`5.053`$ and $`13.034`$. Two are positive, and the faster one doubles a small error about every 0.05 s.
- **One motor is enough near upright.** The controllability matrix $`[B\;\;AB\;\;A^2B\;\;A^3B]`$ has rank 4, so the motor can control all four states.
- **Measuring only the two angles would be enough to estimate the speeds.** The observability matrix with the first two rows of $`C_y`$ also has rank 4. This check was done in Python.
- **The linear model matches the full one near upright.** In MATLAB, $`A`$ and $`B`$ agree with a numerical derivative of the nonlinear model to 2.63e-10.

### Pushes on the joints

Outside torques enter through their own matrix:

```math
\dot x = Ax + Bu + E\tau_d,\qquad E=\begin{bmatrix}0\\M_0^{-1}\end{bmatrix}=\begin{bmatrix}0&0\\0&0\\90.241&-225.602\\-225.602&721.926\end{bmatrix}
```

The push tests act on joint 2, so they use the second column. That column is much larger than $`B`$, so a small push at the elbow moves the arm a lot.

### Closed loop

With full-state feedback $`u=-Kx`$, the linear model becomes

```math
\dot x = (A-BK)x
```

Its eigenvalues say whether the balance is stable for small motions. The LQR section gives $`K`$ and those eigenvalues. The linear model leaves out the 3 N·m limit, so how far the arm can lean and still recover comes from the nonlinear simulations.

### Where the code differs from the state-space notes

The state equations, $`A`$, $`B`$ and $`E`$ are the same in the code and in Wesley's state-space notes (`pendubot-state-space.pdf` in the portfolio). The notes call the inertia matrix $`D`$. The controllers differ in a few places, and this report describes the code:

**Controller differences between the state-space notes and the code:**

| Part | In the notes | In the code |
|---|---|---|
| PID | Link 1's angle only | Also a PD loop on link 2's absolute angle, because link 1 alone cannot hold up link 2 |
| Fuzzy inputs | One angle error and its rate, or all four states | One combined angle error and one combined rate error |
| Fuzzy rules | Illustrative table | Same table except two cells: both inputs NS gives NB instead of NS, and both PS gives PB instead of PS |
| Fuzzy output | Centroid, or a weighted average | Weighted average |
| NMPC cost | Includes a cost on torque changes | No cost on torque changes |

## 5. Plant checks

### The plant code solves its equations correctly

This checks the math and the code. It does not test whether the assumed parameters are realistic.

| Check | Result | Limit |
|---|---|---|
| Acceleration at rest, upright and hanging | 9.21e-15 | 1e-10 |
| Energy drift over 10 s, no torque or friction | 1.43e-10 J | 1e-6 J |
| Work balance error over 5 s, with torque and friction | 2.45e-12 J | 1e-6 J |
| Released 0.01 rad from hanging, largest link 1 deviation | 0.01 rad | 0.05 rad |
| Released 0.01 rad from upright, largest link 1 deviation | 5.00 rad | Must exceed 1 rad |
| Largest energy increase during a free fall | 0 J | 1e-6 J |

Hanging is stable and upright is not, as expected. In the 10 s free fall, friction takes the energy from 1.3289 J down to -1.1615 J, close to the -1.3340 J of the arm at rest hanging.

![Free fall from 5 deg](../results/val_fall.png)

*Free fall from 5 deg with no motor torque. Link 2 spins through several full turns, so angles beyond 360 deg are normal.*

![Energy drift with no torque or friction](../results/val_energy.png)

*Energy drift with no torque or friction. The scale is $`10^{-11}`$ J, so this is only solver error.*

![Released 0.01 rad from each rest position](../results/val_equilibria.png)

*Released 0.01 rad from each rest position. Near hanging the arm only rocks. Near upright it falls.*

### Simulink matches the equations

| Check | Result | Limit |
|---|---|---|
| Largest angle difference from `ode45`, 2 s fall | 1.29e-7 rad | 0.001 rad |
| Energy block difference | 0 J | 1e-9 J |
| Torque limit | Asked for 10 N·m, applied 3 N·m | 3 N·m |

![Simulink against ode45](../results/sim_vs_ode45.png)

*The Simulink and `ode45` curves lie on top of each other.*

The free motion is very sensitive to small differences, so this comparison is kept to 2 s.

![The Simulink plant](../results/simulink_plant.png)

*The Simulink plant. The solver is fixed-step `ode4` with a 1 ms step.*

![Closed-loop Simulink model](../results/simulink_closed_loop.png)

*Closed-loop Simulink model.*

## 6. Swing-up and switching

### How it works

Swing-up works on energy. The arm needs $`E_\mathrm{top}=p+s`$ = 1.334 J to stand upright, so the controller first picks the link 1 acceleration

```math
v = -k_p q_1 - k_d\dot q_1 + (E_\mathrm{top}-E)(k_e\dot q_1 + k_x\dot q_2)
```

The first two terms pull link 1 toward upright. The last one adds energy when there is too little and removes it when there is too much. If the arm is almost still but far from the right energy, $`v`$ gets an extra push to start it moving.

The motor torque that produces $`v`$ comes from the equations of motion. The elbow equation gives link 2's acceleration, and the motor equation then gives the torque:

```math
\ddot q_2 = \frac{-M_{12}v - h\sin q_2\,\dot q_1^2 + s\sin(q_1+q_2) - b_2\dot q_2}{M_{22}}
```

```math
\tau = M_{11}v + M_{12}\ddot q_2 - h\sin q_2(2\dot q_1\dot q_2+\dot q_2^2) - p\sin q_1 - s\sin(q_1+q_2) + b_1\dot q_1
```

**Switching to balance.** Closeness to upright is measured with $`V=z^TPz`$, where $`z`$ is the state with both angles wrapped to within half a turn, and $`P`$ comes from the LQR design. Every 1 ms the controller checks:

- **Swing-up to balance:** $`V`$ must be below 40, and a simulation 0.4 s ahead with the torque limit must show the arm staying up. That means $`V`$ never goes above 120 and ends no higher than it started.
- **Balance to swing-up:** if $`V`$ goes above 120, the catch failed and swing-up starts again.

**Swing-up and switching settings. All are design choices:**

| Setting | Value | Meaning |
|---|---|---|
| $`k_p`$ | 4 1/s² | Pulls link 1 toward upright |
| $`k_d`$ | 1.6 1/s | Damps link 1 |
| $`k_e`$ | 4.6 | Energy pumping through link 1's speed |
| $`k_x`$ | 3 | Energy pumping through link 2's speed |
| Kick | 8 rad/s² | Added when both speeds are under 0.05 rad/s and the energy is off by more than 0.2 J |
| Start balancing below | $`V=40`$ | Then the look-ahead decides |
| Give up above | $`V=120`$ | Back to swing-up |
| Look-ahead | 0.4 s, 2 ms steps | Simulates the balance controller with the torque limit |

The balance gains and the switching limits come from the portfolio demo. The look-ahead was added in this project.

### Why the friction and the swing-up changed

**In the first version of this project, link 2 could spin around many times during a swing-up.** That does not look like a real arm. On December 28 the elbow got friction and the swing-up got gentler gains, and the MATLAB and Simulink tests were run again. Results that were not rerun are labeled.

**What changed:**

| Setting | Before | Now |
|---|---|---|
| Elbow friction $`b_2`$ | 0 | 0.0014 N·m·s/rad |
| $`k_p`$ | 6 1/s² | 4 1/s² |
| $`k_d`$ | 4 1/s | 1.6 1/s |
| $`k_e`$ | 80 | 4.6 |
| $`k_x`$ | 8 | 3 |
| Kick | 8 rad/s² | 8 rad/s² |

- **The swing-up was the main cause.** All four controllers share it, and it added energy so strongly that link 2 could spin. Friction alone did not stop that.
- **Weaker is not always better.** One weaker set of gains got stuck from many fast starts, because the elbow friction removed energy as fast as the swing-up added it. The final gains avoid that.
- **The elbow friction is an assumption.** The number was identified for a different, real Pendubot, in [a hybrid control paper from UC Santa Cruz](https://hybrid.soe.ucsc.edu/sites/default/files/preprints/25.pdf). The paper does not give the units, and this arm would have its own value.
- **The controllers know about this friction.** It is part of the model they are designed from. The dry friction in the realistic simulation is a separate test, and the controllers are not told about it.

The search for the cause used **separate copies of the model, not MATLAB**.

### Checking ahead fixed the switching

**This comparison is from before the friction and the swing-up changed.** The first rule was not run again.

| Result | First switching rule | Current rule |
|---|---|---|
| Both links stay within 2 deg from | 3.82 s | **2.28 s** |
| Mode switches | 13 | **1** |
| Final angle error, 8 s run | 2.58e-07 deg | 6.92e-10 deg |

Both columns are Simulink runs with the old swing-up gains.

**Why the first rule struggled:** it switched to balancing whenever the arm looked close to upright, even when LQR could not hold it. The arm fell out and had to try again.

**The fix:** before switching, the controller now simulates LQR 0.4 s ahead with the torque limit applied. It switches only if LQR would hold the arm.

![First switching rule](figures/swingup_first_rule.png)

*First rule with the old gains: the mode flips between swing-up (0) and balance (1) 13 times.*

With the new gains and elbow friction, the current rule stays within 2 deg from **2.27 s**, still with 1 switch. The final angle error is 6.6e-10 deg after 8 s. Plain MATLAB gives the same time and 1 switch, and the two match exactly over the first second.

![Current switching rule](../results/swingup_simulink.png)

*Current rule and new gains: one switch, and the arm stays up.*

The motor reaches the assumed 3 N·m limit during swing-up. A different limit could therefore change this result.

![The same swing-up in plain MATLAB](../results/swingup_matlab.png)

*The same swing-up in plain MATLAB.*

### From 20 random starts near hanging

| Result | Value |
|---|---|
| Balanced | 20 of 20 |
| Median time to stay within 2 deg | 2.03 s |
| Slowest | 2.54 s |
| Average mode switches | 1.0 |

Every run needed 1 switch. Each start was within about 17 deg of hanging on both angles, with speeds up to 1 rad/s.

![Random starts](../results/random_starts.png)

### The fix gives cleaner catches, not faster ones on average

A larger comparison, also from before the change, used 400 random starts in **a separate Python copy of the model, not MATLAB**:

| Rule | Balanced | Median time | Average switches |
|---|---|---|---|
| V < 5, no look-ahead | 376 of 400 | 4.11 s | 1.7 |
| V < 10, no look-ahead | 378 of 400 | 4.35 s | 2.4 |
| V < 20, no look-ahead | 379 of 400 | 4.25 s | 7.5 |
| V < 40, no look-ahead (first rule) | 400 of 400 | 2.14 s | 8.5 |
| V < 40 with look-ahead (current rule) | 400 of 400 | 2.29 s | 1.2 |

The current rule was slightly slower at the median than the first one but switched far less. Stricter limits without the look-ahead missed some starts. The drop from 3.82 s to 2.28 s is one start, so it should not be quoted as a typical speedup.

## 7. LQR balance

### Design and stability

LQR uses `tau = -K*z`, where `K` minimizes this cost on the linear model from section 4:

```math
J=\int_0^\infty\left(z^TQz+R\,\tau^2\right)dt,\qquad Q=\mathrm{diag}(10,40,1,1),\quad R=2
```

The gain is `K = [-30.296 -26.197 -6.680 -3.503]`.

The weights come from the portfolio demo. $`P`$ solves the Riccati equation, and $`K`$ follows from it:

```math
A^TP + PA - PBR^{-1}B^TP + Q = 0,\qquad K = R^{-1}B^TP
```

```math
P=\begin{bmatrix}203.143&135.033&44.099&17.908\\135.033&98.006&29.803&12.154\\44.099&29.803&9.734&3.953\\17.908&12.154&3.953&1.612\end{bmatrix}
```

The entries of $`P`$ were computed in Python and reproduce the $`K`$ from MATLAB. $`P`$ also measures closeness to upright in the switching rule.

| | Real parts of eigenvalues |
|---|---|
| No control | -14.191, -5.088, 5.053, 13.034 |
| With LQR | -172.786, -6.030, -6.030, -3.853 |

Two positive values without control mean the arm falls by itself. With LQR all are negative, so upright is stable for small angles. The linear model matches a numerical derivative of the full model to 2.63e-10, and the arm is controllable from the shoulder motor alone.

### Balance and push tests

| Test | Back within 2 deg | Peak, link 1 / link 2 | Peak torque | RMS torque, 5 s |
|---|---|---|---|---|
| Start 5 deg off on link 1 | 0.88 s | 10.68 / 12.96 deg | 2.64 N·m | 0.091 N·m |
| 0.05 N·m push on joint 2 for 0.1 s | 0.76 s after the push ends | 7.19 / 10.57 deg | 0.27 N·m | 0.059 N·m |

Simulink gives the same peaks and times. Its angles differ from MATLAB's by 0 deg in the first test and at most 0.0156 deg in the second.

- **Link 1 leans further before it recovers.** From 5 deg it first moves out to 10.68 deg, because the motor has to move link 1 to bring link 2 back.
- **A 5 deg lean already uses most of the motor.** Its 2.64 N·m peak is 88% of the assumed limit, though only for an instant.

![LQR from 5 deg](../results/lqr_balance.png)

![LQR after a push](../results/lqr_pulse.png)

![The same two LQR tests in Simulink](../results/lqr_simulink.png)

*The same two LQR tests in Simulink.*

### Choosing the LQR weights

| Choice | Q diagonal | R | Settles from 5 deg | Link 2 peak after push | RMS torque, 5 deg | Largest lean it recovers from |
|---|---|---|---|---|---|---|
| **Current** | 10, 40, 1, 1 | 2 | 0.88 s | 10.57 deg | 0.091 N·m | 24 deg |
| Less torque | 10, 40, 1, 1 | 8 | 0.88 s | 11.18 deg | 0.079 N·m | 23 deg |
| More torque | 10, 40, 1, 1 | 0.5 | 0.88 s | 10.25 deg | 0.104 N·m | 24 deg |
| Tighter angles | 40, 160, 1, 1 | 2 | **0.70 s** | 10.77 deg | 0.113 N·m | 19 deg |
| More damping | 10, 40, 4, 4 | 2 | 1.25 s | 10.26 deg | 0.098 N·m | **27 deg** |

Speed trades against safety margin. Tighter angles settle fastest but recover from the smallest lean, and more damping does the opposite. Changing `R` alone has a much smaller effect on both. The current weights stay because they sit in the middle.

The largest lean was tested on link 1 in 1 deg steps, starting from rest with link 2 in line.

## 8. How PID, fuzzy and NMPC work

LQR is covered in the previous section. The other three use the same swing-up, switching and torque limit, and replace only the balance torque.

### PID

A PID on link 1 alone cannot hold up link 2. This controller adds a PD loop on link 2's absolute angle, and both loops share the one motor:

```math
\tau = k_{p1}q_1 + k_{d1}\dot q_1 + k_{i}\!\int\! q_1\,dt + k_{p2}(q_1+q_2) + k_{d2}(\dot q_1+\dot q_2)
```

**PID gains, from the portfolio demo:**

| Gain | Value | Acts on |
|---|---|---|
| $`k_{p1}`$ | 3.2789 | Link 1 angle |
| $`k_{d1}`$ | 2.58753 | Link 1 speed |
| $`k_i`$ | 2.0 | Integral of link 1's angle, limited to ±0.5 rad·s |
| $`k_{p2}`$ | 25.21231 | Link 2 absolute angle |
| $`k_{d2}`$ | 3.42211 | Link 2 absolute speed |

- **The positive signs are correct here.** Pushing link 1 one way whips link 2 the other way, so the usual signs flip.
- **Without the integral it is close to LQR.** Written as $`\tau=-Kx`$, its four gains are $`-28.491`$, $`-25.212`$, $`-6.010`$ and $`-3.422`$. LQR's are $`-30.296`$, $`-26.197`$, $`-6.680`$ and $`-3.503`$.
- **The integral makes it slower.** It adds a slow eigenvalue at $`-0.70`$, computed in Python. LQR's slowest is $`-3.85`$. This matches the slow creep back to upright in the tests.
- **The gains are fixed numbers.** They do not update if the masses change.

### Fuzzy logic

The controller combines the four states into two inputs, using the LQR gains and a scale of $`S`$ = 30 N·m. Both are limited to ±1:

```math
e = -\frac{K_1q_1+K_2q_2}{S},\qquad \dot e = -\frac{K_3\dot q_1+K_4\dot q_2}{S}
```

Each input is sorted into five overlapping triangles: negative big (NB), negative small (NS), zero (ZE), positive small (PS) and positive big (PB). Their peaks are at $`-1`$, $`-0.4`$, 0, 0.4 and 1. The 25 rules are:

**Fuzzy rules. Rows are the angle error and columns are the rate error:**

|  | NB | NS | ZE | PS | PB |
|---|---|---|---|---|---|
| **NB** | NB | NB | NB | NS | ZE |
| **NS** | NB | NB | NS | ZE | PS |
| **ZE** | NB | NS | ZE | PS | PB |
| **PS** | NS | ZE | PS | PB | PB |
| **PB** | ZE | PS | PB | PB | PB |

The strength $`w_i`$ of each rule is the smaller of its two memberships. The torque is the weighted average of the rule outputs $`c_i`$, which are $`-1`$, $`-0.5`$, 0, 0.5 and 1:

```math
\tau = S\,\frac{\sum_i w_ic_i}{\sum_i w_i}
```

Because the inputs use the LQR gains, this is a nonlinear version of LQR and not an independent design.

### Nonlinear model predictive control

NMPC simulates the full nonlinear model ahead, finds the torque plan with the lowest cost, applies the start of it, and plans again. The cost uses the same $`Q`$, $`R`$ and $`P`$ as LQR:

```math
J = \sum_{k=0}^{N-1}\left(z_k^TQz_k + R\,\tau_k^2\right)\delta t + z_N^TPz_N
```

The plan is a set of corrections $`v_b`$ on top of the LQR torque, one per time block, and both parts respect the motor limit:

```math
\tau_k = \mathrm{sat}\big(\mathrm{sat}(-Kz_k)+v_b\big),\qquad \mathrm{sat}(\tau)=\max(-3,\min(3,\tau))
```

**NMPC settings:**

| Setting | Value |
|---|---|
| Prediction length | 0.4 s |
| Plan | 8 corrections, 50 ms each |
| Time between plans | 10 ms |
| Prediction step | 5 ms, fourth-order Runge-Kutta |
| Optimizer | Gauss-Newton with a line search, at most 3 steps per plan |
| Largest correction | ±6 N·m, before the 3 N·m limit |

- **The LQR part runs every 1 ms between plans.** It keeps the prediction stable.
- **Each plan starts from the better of the last plan and plain LQR.** The plan it chooses is therefore never predicted to be worse than LQR.
- **It can miss a better plan from a large lean**, because the optimizer only searches near its starting guess.
- **The solver was written for this project** and needs no extra toolbox.

## 9. The four controllers compared

### How the tests are run

All four use the same swing-up, torque limit and switching logic. Only the balance controller changes. The 0.4 s look-ahead uses whichever controller is active, except that NMPC uses LQR's look-ahead to save time.

Every run steps the full nonlinear model with fourth-order Runge-Kutta at 1 ms, and holds the torque constant during each step. The torque is always limited to 3 N·m. In balance-only tests, swing-up is off and the motor switches off for good once link 1 passes 90 deg.

**How the results are measured:**

| Result | Definition |
|---|---|
| Time to stay within 2 deg | The last time either wrapped angle is more than 2 deg from upright. In push tests it counts from the end of the push |
| Peak | Largest absolute angle during the run |
| Overshoot | How far link 1 swings past upright, in the 5 deg test |
| Final error | Larger of the two angle errors, averaged over the last second |
| RMS torque | Root mean square of the limited torque over the whole run |
| Balanced | Both links stay within 2 deg for at least the last 0.5 s |

### The three standard tests

| Test | Result | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|---|
| **5 deg start** | Back within 2 deg | **0.88 s** | 2.47 s | 0.92 s | **0.88 s** |
| | Peak, link 1 / link 2 | 10.68 / 12.96 deg | 11.10 / 13.30 deg | 10.60 / 12.75 deg | 10.70 / 12.98 deg |
| | Peak / RMS torque | 2.64 / 0.091 N·m | 2.49 / 0.092 N·m | 3.00 / 0.094 N·m | 2.42 / 0.088 N·m |
| **Push** | Back within 2 deg, after it ends | **0.76 s** | 2.04 s | 0.79 s | 0.77 s |
| | Peak, link 1 / link 2 | 7.19 / 10.57 deg | 8.05 / 10.91 deg | 7.11 / 10.43 deg | 7.22 / 10.58 deg |
| | Peak / RMS torque | 0.27 / 0.059 N·m | 0.24 / 0.066 N·m | 0.27 / 0.058 N·m | 0.27 / 0.059 N·m |
| **Swing-up from hanging** | Back within 2 deg | 2.27 s | 5.32 s | 1.88 s | **1.41 s** |
| | Peak / RMS torque | 3.00 / 0.527 N·m | 3.00 / 0.516 N·m | 3.00 / 0.366 N·m | 2.64 / 0.318 N·m |

RMS torque is over the full run, which is 5 s for the first two tests and 10 s for swing-up.

Simulink gives the same settling times in all twelve runs. Its angles stay within 0.0157 deg of MATLAB's. For swing-up, that angle comparison covers only the first second.

### What this shows

- **LQR and fuzzy are nearly tied near upright.** That is expected, because the fuzzy controller is built from the LQR gains. It is not an independent design.
- **NMPC matches LQR for small motions.** That is also expected, because both use the same cost and LQR is already the best answer when the arm stays near upright and the torque limit is not reached.
- **PID is slower because it overshoots.** From the 5 deg start it swings 3.07 deg past upright, then creeps back as its integral term fades. It is still 0.47 deg off on average over the last second, while the others are at almost zero.
- **Fuzzy reaches the 3 N·m limit from only a 5 deg lean.** LQR peaks at 2.64 N·m and PID at 2.49 N·m, so fuzzy has the least torque to spare at the start.
- **One swing-up run is not a ranking.** The next section uses many starts instead.

**Final error in the three standard tests, in degrees:**

| Test | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|
| 5 deg start | 4.1e-6 | 0.47 | 1.7e-5 | 4.0e-6 |
| Push | 1.9e-4 | 0.76 | 4.9e-4 | 1.9e-4 |
| Swing-up | 3.6e-12 | 0.11 | 1.5e-11 | 9.1e-14 |

PID is the only one that is still visibly off at the end of these runs. Its integral term needs more time to fade.

![5 deg start](../results/controllers_balance.png)

![Push on joint 2](../results/controllers_pulse.png)

![Swing-up from hanging](../results/controllers_swingup.png)

### Many starts

Every controller got the same starts, spread evenly over a range:

- **Balance only:** 100 starts within 30 deg of upright on each joint and up to 1 rad/s, 5 s each.
- **Swing-up:** 50 starts within about 17 deg of hanging on each joint and up to 1 rad/s, 10 s each.

| Test | Result | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|---|
| **Balance only** | Balanced | 67 of 100 | 70 of 100 | 68 of 100 | **76 of 100** |
| | Median / slowest time | 1.04 / 1.31 s | 3.14 / 4.27 s | 1.04 / 1.24 s | 1.07 / 1.72 s |
| | Median RMS torque | 0.171 N·m | 0.178 N·m | 0.173 N·m | 0.183 N·m |
| **Swing-up** | Balanced | **50 of 50** | **50 of 50** | **50 of 50** | **50 of 50** |
| | Median / slowest time | 2.12 / 2.67 s | 5.34 / 5.65 s | 1.84 / 2.66 s | **1.44** / 1.85 s |
| | Median RMS torque | 0.539 N·m | 0.517 N·m | 0.326 N·m | 0.318 N·m |
| | Average mode switches | 1.0 | 1.0 | 1.0 | 1.0 |

A run counts as balanced if both links stay within 2 deg for at least the last 0.5 s. **Times and torques cover only the starts each controller balanced**, so the columns do not cover the same set of runs.

![Share of starts balanced over time](../results/comparison_starts.png)

![Which balance starts worked](../results/comparison_region.png)

*Each mark is one balance start. The starting speeds also differ, which is why failures and successes sit close together.*

- **NMPC recovers from the most starts near upright.** It balanced 7 that none of the others could, and missed only 1 that another controller balanced. Nobody balanced 23 of the 100.
- **NMPC does not use more torque for balancing.** Its 0.183 N·m median is higher than LQR's only because it includes harder starts. On the 67 starts that all four balanced, NMPC used the least: 0.164 N·m, against 0.171 for LQR, 0.173 for PID and 0.171 for fuzzy.
- **NMPC swings up fastest.** It beat LQR from all 50 starts, typically by 0.70 s. Fuzzy beat LQR from 44 of them, typically by 0.27 s. These two also use the least torque.
- **PID is the slowest.** It took longer than LQR from every start, typically by 3.1 s, because its integral term fades slowly.
- **Every swing-up caught the arm at the first try.** Each run switched to balancing once and never fell back. With the old swing-up gains, NMPC missed one of the 50 starts.

**The 90 deg rule affects NMPC's score.** In balance-only tests the motor switches off once link 1 passes 90 deg, and that counts as a fall. Without this rule, NMPC could swing the arm down and around and catch it again. It then balanced 99 of 100 in **an earlier run with the old friction, in a separate copy of the model, not MATLAB**.

### NMPC recovers from larger leans

| Start on link 1 | LQR | NMPC |
|---|---|---|
| 20 deg | 1.15 s | 1.16 s |
| 25 deg | Did not settle | **1.15 s** |
| 28 deg | Did not settle | **1.10 s** |
| 30 deg | Did not settle | **0.96 s** |
| 32 deg | Did not settle | Did not settle |
| 36 deg | Did not settle | Did not settle |

Times are until both links stay within 2 deg, in 2.5 s runs. NMPC's limit is somewhere between 30 and 32 deg, against 24 deg for LQR. It does better because it plans around the torque limit, while LQR ignores it.

**What happens from 30 deg:**

- **LQR** hits the 3 N·m limit immediately and cannot catch the arm. Link 1 passes horizontal at 0.13 s.
- **NMPC** lets link 1 swing out to about 65 deg, then brings both links back.

![LQR and NMPC from 30 deg](../results/nmpc_vs_lqr.png)

*From 30 deg, LQR falls and NMPC balances. The LQR trace stops when the motor switches off.*

The motor switches off once link 1 passes 90 deg in balance-only tests. [The video](../results/final_lean30.mp4) shows all four controllers from this start.

### NMPC meets its deadline in most runs

A new plan is due every 10 ms. These are the solve times on Wesley's computer:

| Run | Median | Slowest |
|---|---|---|
| 5 deg and push tests | 1.3 ms | 3.8 ms |
| 100 balance starts | 1.3 ms | 5.4 ms |
| Before the change, 5 deg and push tests | 1.3 ms | 46.6 ms |
| Before the change, the same tests again | 1.3 ms | 10.5 ms |

- **The slowest time changes a lot between runs.** None of the newest solves took over 10 ms, but some earlier ones did. That suggests the computer causes the spikes more than the problem does, but this was not tested.
- **The simulation hides late plans.** It waits for each solve, so a late plan never affects the motion.
- **Swing-up is no harder.** The slowest solve in the swing-up from hanging took 4.0 ms.

### Unknown mass on link 2

This test adds a mass at the tip of link 2 without telling the controllers. The swing-up energy target, the check before balancing and NMPC's predictions all still use the original arm, so they are all slightly wrong. For scale, link 2 itself is 0.243 kg.

Each controller got 50 starts near upright and 20 near hanging, from the same ranges and with the same run lengths and pass rule as before.

**Balance only, starts balanced out of 50:**

| Unknown mass | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|
| 0 kg | 33 | 34 | 33 | **38** |
| 0.05 kg | 28 | 31 | 28 | **32** |
| 0.1 kg | 26 | 29 | 26 | **31** |
| 0.2 kg | 22 | **26** | 22 | 23 |
| 0.4 kg | 16 | **22** | 16 | 16 |

**Swing-up, starts balanced out of 20:**

| Unknown mass | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|
| 0 kg | **20** | **20** | **20** | **20** |
| 0.05 kg | 17 | 17 | 18 | **20** |
| 0.1 kg | **20** | 19 | 17 | 12 |
| 0.2 kg | **6** | 1 | 4 | 1 |
| 0.4 kg | **1** | 0 | 0 | 0 |

![Starts balanced with an unknown mass](../results/added_mass.png)

*Share of starts balanced as the unknown mass grows. In the left plot, LQR and fuzzy overlap.*

- **Every controller balances from fewer starts as the mass grows.** At 0.4 kg, PID keeps 22 of its 34 and the others keep 16.
- **NMPC loses its lead.** It is ahead up to 0.1 kg, but behind PID from 0.2 kg, and level with LQR and fuzzy at 0.4 kg.
- **PID holds up best at 0.4 kg.** It balanced every start that the others did, plus 6 more.
- **Swing-up copes with a small error, not a large one.** All four balanced at least 17 of 20 at 0.05 kg. NMPC drops to 12 at 0.1 kg, and at 0.2 kg only 1 to 6 work.
- **This is the cost of the gentler swing-up.** With the old gains and no elbow friction, 9, 12, 5 and 11 swing-ups worked at 0.2 kg for LQR, PID, fuzzy and NMPC, and 6, 14, 5 and 17 at 0.4 kg. Both changes were made together, so the test does not separate them.

**Small differences in the swing-up counts may be chance.** There are only 20 starts per mass. LQR's rise from 17 at 0.05 kg to 20 at 0.1 kg is one example.

**Push on joint 2, recovery time / peak of link 2.** Every run recovered.

| Unknown mass | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|
| 0 kg | 0.76 s / 10.57 deg | 2.04 s / 10.91 deg | 0.79 s / 10.43 deg | 0.77 s / 10.58 deg |
| 0.05 kg | 0.63 s / 7.68 deg | 0.69 s / 7.81 deg | 0.66 s / 7.52 deg | 0.64 s / 7.72 deg |
| 0.1 kg | 0.52 s / 6.13 deg | 0.61 s / 6.15 deg | 0.54 s / 5.94 deg | 0.52 s / 6.19 deg |
| 0.2 kg | 0.38 s / 4.54 deg | 0.50 s / 4.40 deg | 0.39 s / 4.30 deg | 0.39 s / 4.61 deg |
| 0.4 kg | 0.21 s / 3.22 deg | 0.34 s / 2.96 deg | 0.20 s / 2.91 deg | 0.21 s / 3.31 deg |

**The push test gets easier with more mass, so it says little about robustness.** The push stays the same size while the arm gets heavier, so the arm moves less and settles sooner.

### Final runs and videos

Each controller swings the arm up from hanging, balances it, and then takes a push on joint 2 at 8 s. This is two runs joined at 7 s, and the second starts exactly where the first ended. The push is the same as before, 0.05 N·m for 0.1 s.

| | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|
| Upright within 2 deg from | 2.27 s | 5.32 s | 1.88 s | 1.41 s |
| Back within 2 deg after the push | 0.76 s | 2.00 s | 0.79 s | 0.77 s |

**All four recover from the push.** PID takes 2.00 s here and 2.04 s in the earlier push test, because this push starts from where its swing-up ended and not from exactly upright. The controller memory is also reset at 7 s.

**From a 30 deg lean, only NMPC recovers.** LQR, PID and fuzzy all fall, which the half-speed video shows side by side. The videos are listed in appendix A.

**The results repeat.** The separate swing-up tests, the comparison runs and the final videos all give the same swing-up times to 0.01 s. A one-minute script, `quick_check`, reran the 5 deg and swing-up tests for all four controllers, the energy check and the Simulink swing-up. All 10 checks passed.

### Limits of this comparison

- **The PID gains are fixed numbers from the portfolio demo.** Section 17 shows how much tuning helps. The gains would also need retuning if the masses change, while the other three update automatically.
- **The portfolio demo's fuzzy controller was not used.** Near upright its math reduces to exactly the LQR law, so comparing the two would show nothing. The version here uses different rules.

## 10. First CAD draft

The first solid model of the arm, motor, encoders and stand opened in Onshape, and both joints swung. The stand has since been made taller and larger, and that version has not been tried in Onshape yet.

![CAD draft](../cad/images/pose.png)

![The CAD draft, posed upright](../cad/images/upright.png)

*The CAD draft, posed upright.*

![The elbow joint with its encoder](../cad/images/elbow.png)

*The elbow joint with its encoder.*

![Section through both joints](../cad/images/section.png)

*Section through both joints.*

Main CAD dimensions. Placeholders are stand-in shapes, not real products.

| Item | Value | Status |
|---|---|---|
| Links | 2 in wide, 1/4 in thick, 6061-T6 | Design value |
| Link length | 11 in between joint centers, 13 in overall | Design value, read as joint to joint |
| Motor | 86 mm square, 14 mm shaft, 90 mm body | Placeholder |
| Encoders | 36 mm diameter, 30 mm long | Placeholder |
| Coupling | 19 mm diameter, 25 mm long | Placeholder |
| Elbow | 8 mm shaft in two 688 bearings, 8 mm gap between links | Assumed |
| Stand | 3 in square tube, 480 x 440 x 12.7 mm base, shaft 750 mm above base | Assumed |
| Controller board | 100 x 100 mm, four 3 mm holes on a 90 mm square | From the finished board design |
| Clear box | 108 x 108 x 45.5 mm, 2 mm clear acrylic | Assumed |
| Motor wires | 2.5 mm phase wires, 1.2 mm Hall wires | Assumed, for looks |
| Battery | 145 x 50 x 50 mm, 765 g | Example product |
| Accessory plate | 200 x 100 x 6 mm, M4 holes every 25 mm | Assumed |
| Emergency stop | 40 mm button, 91.5 mm tall | Assumed |

In Onshape, each of the three imported groups needs a Group, the stand is fixed, and two Revolute mates form the joints. Strength and tipping were not analyzed.

The link width, thickness and 11 in length are design values. The motor, encoders, coupling, elbow bearings and stand are assumed.

**The stand has room for more than the arm.** It now has an example battery, an emergency stop, a brake resistor and a plate for attaching other parts. These are assumed or example parts, and nothing was built.

![The base, with the battery and emergency stop on the left, the accessory plate in front, and the controller board and brake resistor on the right](../cad/images/base.png)

*The base, with the battery and emergency stop on the left, the accessory plate in front, and the controller board and brake resistor on the right.*

**The finished controller board from section 11 is in the model.** It sits on the base in a clear box, to the right of the post. Like the rest of the model, it is designed but not built.

![The controller board in its clear box, with the wires](../cad/images/board.png)

*The controller board in its clear box, with the wires. Chips are plain blocks, and the smallest parts are left out.*

- **The arm clears everything on the stand.** Hanging straight down, it passes 74.3 mm above the emergency stop, the tallest item on the base, and 120 mm above the clear box. The closest wire is 90 mm from any moving part, at any joint angles.
- **The battery takes the place of a 24 V supply.** The example is a 6-cell, 22.2 V, 5000 mAh lithium pack. Full, it is about 25.2 V, which is below the board's 32.2 V cut-off. No charger or low-battery alarm is included.
- **The wires are only for looks.** The motor and Hall sensor wire colors come from the example motor's datasheet. The other colors and all routes are assumed. The cable to encoder 2 is not drawn, because it would have to move with the arm.
- **The box has openings for the connectors.** It has to come off to reach the buttons, the debug pins or the screws of the 24 V terminal.
- **No simulation result changes.** The links, joints, motor and link masses are the same as before, because everything new is on the fixed stand.
- **Wesley's saved Onshape file is older.** `cad/step/pendubot_onshape.step` still has the first, shorter stand. The new model has to be imported again, with its mates redone. The steps are in `cad/CAD_NOTES.md`.

**The simulation does not use the CAD masses.** They are estimates from handbook densities:

| | Mass | Joint to center of mass | Inertia about center of mass |
|---|---|---|---|
| Used in the simulation, each link | 0.2433 kg | 0.1397 m | 0.001583 kg·m² |
| CAD estimate, link 1 with attached parts | 0.5765 kg | 0.1467 m | 0.008302 kg·m² |
| CAD estimate, link 2 with attached parts | 0.3449 kg | 0.1051 m | 0.003331 kg·m² |

- **Link 1 is more than twice as heavy as in the simulation**, mainly because it carries encoder 2 and the joint hardware.
- **There would be less torque to spare.** Holding the arm straight out sideways would take about 2.1 N·m, against 1.3 N·m with the simulated masses. That is about 70% of the assumed 3 N·m limit.

Using these masses in the simulation would mean rerunning every controller test. Details are in [the CAD notes](../cad/CAD_NOTES.md).

## 11. Controller board

This board would run the controller on a real arm. It drives the shoulder motor and reads both joint encoders. **It was designed and rule-checked on a computer. It was never ordered, built or tested**, and no circuit simulation was run.

![The controller board in KiCad](../pcb/exports/board_3d.png)

*The controller board in KiCad. The motor connector is a stand-in shape.*

### What it has to do

Requirements. The load comes from the simulated swing-up with the assumed masses.

| Need | Value | Where it comes from |
|---|---|---|
| Supply | 24 V | Design choice |
| Motor torque | 3 N·m | The limit assumed in the simulation |
| Motor current at 3 N·m | 9.4 A | Example motor, 0.320 N·m/A |
| Peak power from the supply | 74 W, or 3.1 A | Simulated swing-up, old gains |
| Encoders | Two, 8000 counts per turn each | Omron E6B2-CWZ1X |
| Emergency stop | Works without firmware | Design choice |

The example motor is an Anaheim BLY343D-48V-1000. It is rated for 2.40 N·m continuously, so 3 N·m is only for short bursts.

### How the power gets to the motor

Power passes through these stages in order:

- **Fuse:** 5 A, slow.
- **Ideal diode (LM74700-Q1):** blocks a reversed supply and stops current from flowing back into it.
- **Surge clamp (SMCJ33A):** limits voltage spikes.
- **Hot-swap switch (LM5069-2):** limits the inrush at power-up and disconnects on a fault.
- **Supply monitor (INA238):** measures current, voltage and power.
- **Motor driver (DRV8323RS) and six 60 V transistors:** switch the three motor phases at 20 kHz. A 5 milliohm shunt in each phase measures its current.

**Power stage settings, calculated from the datasheet formulas:**

| Setting | Result |
|---|---|
| Supply current limit | 5.5 A, or 4.85 to 6.15 A with tolerance |
| Power limit in the hot-swap switch at start | 25 W |
| Time to charge the main capacitors | 9.4 ms |
| Fault timer | 22 ms, 15 ms at worst |
| Turns on above, off below | 19.1 V, 17.1 V |
| Overvoltage cut-off, and back on | 32.2 V, 30.1 V |
| Brake resistor on, and off | 28.0 V, 26.5 V |
| Phase current measured up to about | 14 A |

**The brake resistor is there because the falling arm returns energy.** Falling from upright to hanging releases up to 2.67 J with the assumed masses. The ideal diode keeps that energy out of the supply, so it would charge the board's capacitors. With no losses they would reach about 89 V, well above the transistors' 60 V rating. Instead, a 10 ohm resistor outside the board switches on at 28.0 V and burns 78 W, so it would absorb all of the energy in about 35 ms. This works without firmware.

**Two separate 5 V converters** feed the encoders and the logic. A shorted encoder cable therefore should not reset the main chip.

### Main chip and pins

The main chip is an STM32F407VGT6 with an 8 MHz crystal. It can run at up to 168 MHz. Every pin is listed in `pcb/PIN_MAP.md`.

**Main pin groups:**

| Job | Pins | Chip function |
|---|---|---|
| Motor PWM, high sides | PA8, PA9, PA10 | TIM1 channels 1 to 3 |
| Motor PWM, low sides | PB13, PB14, PB15 | TIM1 complementary outputs |
| Emergency stop | PB12 | TIM1 break input |
| Encoder 1, shoulder | PA6, PA7, index PC4 | TIM3 |
| Encoder 2, elbow | PB6, PB7, index PB5 | TIM4 |
| Phase currents | PA0, PC0, PC1 | ADC1 |
| Supply voltage | PA1 | ADC1 |
| Temperatures | PC5, PA4, PA5, PB0 | ADC1 |
| Driver settings | PB10, PC2, PC3, PB11 | SPI2 and a select line |
| Driver enable and fault | PC8, PC9 | GPIO |
| Motor Hall sensors | PD13, PD14, PD15 | GPIO |
| Supply monitor | PB8, PB9, alert PD1 | I2C1 |
| USB | PA11, PA12 | USB full speed |
| Serial | PA2, PA3 | USART2 |
| Debug | PA13, PA14, PB3 | SWD |

**The emergency stop acts in two ways.** Opening the switch, or breaking its wire, turns the driver off through a logic gate. It also reaches the timer's break input, which stops the PWM.

### Connectors to the arm

Three D-sub connectors link the board to the arm. They are sized by the current they carry.

**The three D-sub connectors:**

| Connector | Type | Carries |
|---|---|---|
| J2 | 5W5, five 40 A contacts | Three motor phases and the brake resistor |
| J3 | 26-pin, high density | Both encoders: signals, 5 V and ground |
| J4 | 9-pin | Motor Hall sensors and the emergency stop switch |

One contact of J2 always carries the 24 V supply while the board is on. J4 looks like a serial port but is not one. The board also has a 24 V screw terminal, USB-C, a debug header and a serial header.

### Layout

The board is 100 x 100 mm with four copper layers and 196 parts. Four 3 mm mounting holes sit on a 90 mm square.

- **Top:** all parts, plus signals.
- **Inner layer 1:** ground.
- **Inner layer 2:** 3.3 V and motor supply.
- **Bottom:** signals.

![Top side](../pcb/exports/board_top.png)

*Top side. Power comes in at the top edge, next to the motor connector. The encoder and Hall connectors are at the bottom edge.*

![Bottom side](../pcb/exports/board_bottom.png)

*Bottom side.*

### What the checks show

**KiCad rule checks:**

| Check | Errors | Other results |
|---|---|---|
| Electrical rules, on the schematic | 0 | 9 harmless warnings in KiCad 10.0.0, none in 10.0.9 |
| Design rules, on the layout | 0 | 0 unconnected items, 0 differences from the schematic, 1 harmless warning in KiCad 10.0.0 |

The warnings only say that some parts differ from that KiCad version's own library copy. One design rule was relaxed: ground pads may connect to the copper around them with one spoke instead of two, because two pins of J3 only have room for one.

**Passing means** that every connection in the schematic is routed, that nothing is shorted or too close, and that the pin types fit together. **It does not mean** that the circuit works. Heating, switching noise, USB signal quality and the real behavior of the power stage were not checked.

### Open items

- **Driver chip pad size.** KiCad's footprint for the DRV8323RS has a 5.15 mm thermal pad. TI also draws this package with a 5.6 mm pad, and the size for this part is not confirmed. The drawing at the end of TI's datasheet would settle it.
- **Motor datasheet mismatch.** The example motor's back-EMF works out to 0.210 V·s/rad, but its torque constant is 0.320 N·m/A. The two do not match, and the reason is unknown. The 9.4 A figure depends on the torque constant.
- **Hot-swap transistor limits.** Its safe operating area graph was not checked.
- **Motor connector footprint.** It was made from the text of the maker's drawing. Its contact positions agree with another published footprint to about 0.2 mm.
- **Other D-sub footprints.** The distance from the pins to the board edge differs between makers.
- **Values usually tuned on a real board.** The snubbers, which damp ringing on the motor phases, only have starting values.
- **Datasheets not opened:** the surge clamp, the two small Schottky diode types, the USB protection chip, the thermistors, the ferrite bead and the buttons. They use KiCad's standard footprints.

The full schematic is in [this PDF](../pcb/pendubot_controller_schematic.pdf), and the layout is in [this one](../pcb/exports/pendubot_controller_layout.pdf).

## 12. Realistic simulation

The runs so far use perfect sensors and a motor that gives exactly the torque it is asked for. This section adds the effects a real arm would have, one at a time and then together. **All four controllers still work with every effect on.** NMPC still balances from the most starts, but only just. All results are from Wesley's MATLAB on December 28, 2026, with the new friction and swing-up gains.

### What is added to the model

The arm, the four controllers and the swing-up are the same as before. `run_case_real.m` puts the new effects between them, and each can be switched off.

**Effects added to the simulation:**

| Effect | Model | Where the values come from |
|---|---|---|
| Angle noise | A random error on each angle reading, new every 1 ms | Assumed test levels |
| Encoder steps | Each angle is rounded to the nearest encoder count | 8000 counts per turn, from the example encoder's datasheet |
| Speeds | Estimated from the measured angles, not read directly | Filter settings are assumed |
| Motor | Winding resistance, inductance, back-EMF and a 24 V limit | Example motor's datasheet |
| Rotor inertia | 1.6e-4 kg·m² added at joint 1, and the controllers know about it | Example motor's datasheet |
| Late torque | The torque arrives a fixed number of 1 ms steps late | Assumed test levels |
| Dry friction | A constant friction torque against the motion at each joint | Assumed test levels |

### Sensors

Each joint reading is the true angle plus noise, rounded to the encoder step $`\Delta`$:

```math
y_i=\Delta\,\mathrm{round}\!\left(\frac{q_i+n_i}{\Delta}\right),\qquad n_i\sim\mathcal{N}(0,\sigma^2),\qquad \Delta=\frac{2\pi}{\text{counts per turn}}
```

With 8000 counts, one step is 0.045 deg.

### Two ways to estimate the speeds

The encoders only give angles, but every controller also needs both speeds. Two estimators are compared.

**The simple filter** divides the change in angle by the 1 ms step $`h`$, then smooths it with a 30 Hz low-pass filter:

```math
\hat{\dot q}_k=\alpha\,\hat{\dot q}_{k-1}+(1-\alpha)\,\frac{y_k-y_{k-1}}{h},\qquad \alpha=e^{-2\pi(30)h}
```

**The Kalman filter** also uses the equations of motion. It predicts the next state from the torque, then corrects the prediction with the measured angles. Because the arm is nonlinear, it is an extended Kalman filter, which linearizes the model again at every step:

```math
\hat x^-_{k+1}=\mathrm{RK4}(\hat x_k,\tau_k),\qquad P^-_{k+1}=A_kP_kA_k^T+Q
```

```math
K_k=P^-_kH^T(HP^-_kH^T+R)^{-1},\qquad \hat x_k=\hat x^-_k+K_k(y_k-H\hat x^-_k)
```

Here $`H`$ picks out the two angles, $`A_k=I+h\,\partial f/\partial x`$, and $`P`$ is the uncertainty of the estimate, not the LQR matrix. The noise terms are

```math
R=\left(\sigma_m^2+\frac{\Delta^2}{12}\right)I,\qquad Q=h^2\,\mathrm{diag}(0,\,0,\,q_a^2,\,q_a^2),\qquad q_a=10\ \mathrm{rad/s^2}
```

where $`\sigma_m`$ is the noise level, but at least 0.0001 rad. The value of $`q_a`$ is assumed.

**The Kalman filter gets some help it would not have on a real arm.** It knows the torque that was really applied, and it also knows the exact masses, lengths and viscous friction. Its results will be somewhat optimistic.

### Motor

The controller's torque request becomes a current request, and then a voltage limited to 24 V:

```math
i_\mathrm{ref}=\frac{\tau_\mathrm{cmd}}{k_t},\qquad V=\mathrm{limit}(Ri_\mathrm{ref}+k_e\dot q_1,\ \pm 24\ \mathrm{V}),\qquad L\frac{di}{dt}=V-Ri-k_e\dot q_1,\qquad \tau=k_ti
```

**Example motor values used in the simulation:**

| Symbol | Meaning | Value |
|---|---|---|
| $`R`$ | Winding resistance | 0.42 ohm |
| $`L`$ | Winding inductance | 1.03 mH |
| $`k_t`$ | Torque constant | 0.320 N·m/A |
| $`k_e`$ | Back-EMF constant | 0.210 V·s/rad, and 0.320 as a second case |

The two constants should be equal in these units, but the datasheet's values do not agree. Both are tested as the back-EMF constant. The current is not limited in these tests.

### Late torque and dry friction

A delay of $`n`$ steps applies the torque that was requested $`n`$ steps earlier. Dry friction acts at both joints as

```math
\tau_{f,i}=-F_{c,i}\tanh\!\left(\frac{\dot q_i}{0.01}\right)
```

The $`\tanh`$ keeps it smooth at zero speed, so this friction slows the arm but cannot hold it perfectly still. The controllers are not told about the delay or the dry friction.

### Tests

**All of these tests have run in Wesley's MATLAB.** A run works if both true angles stay within 2 deg for at least the last 0.5 s.

**Tests of the realistic simulation, with their outline numbers:**

| Test | What is tried | Main result |
|---|---|---|
| 8.1 Noise | 0.05 to 1 deg of noise, both estimators, 10 noise patterns per case | Every run works up to 0.2 deg with the Kalman filter, and up to 0.1 deg with the simple filter |
| 8.2 Encoder | 64 to 8000 counts per turn, both estimators, 10 starts per case | With the Kalman filter, 79 of 80 runs work at 1024 counts and all 80 at 8000 |
| 8.2 Motor | Ideal motor and both back-EMF values, 20 noise patterns per case | Every run works, using at most 7.5 V of the 24 V |
| 8.3 Delay | 0 to 25 ms, with 50 balance starts and 20 swing-ups each | 5 ms is fine. At 10 ms no run settles |
| 8.3 Friction | 0 to 20 mN·m per joint, with the same starts | At 3 mN·m no run settles, but most stay up |
| 8.4 All at once | The comparison from section 9 with every effect on | Fewer balance starts for three of the four, and 199 of 200 swing-ups work |
| 8.5 Wrong parameters | The arm's masses, lengths, centers of mass, inertias and viscous friction all wrong at once | At least 98 of 100 arms balance even at 30 percent error, but swing-up drops to between 76 and 91 |
| 8.6 Recovery map | 441 starting angles per controller, from rest. Ideal sensors and motor | NMPC saves the most, 201 of 441 |

### Noise

**The Kalman filter copes with about twice as much noise as the simple filter.** Each count below is out of 30: a 5 deg start, a push and a swing-up, with 10 noise patterns each.

**Runs that worked, out of 30, with angle noise:**

| Speeds from | Noise | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|---|
| Simple filter | 0.05 and 0.1 deg | 30 | 30 | 30 | 30 |
| Simple filter | 0.2 to 1 deg | 0 | 0 | 0 | 0 |
| Kalman filter | 0.05 to 0.2 deg | 30 | 30 | 30 | 30 |
| Kalman filter | 0.5 deg | 27 | 25 | 27 | 27 |
| Kalman filter | 1 deg | 6 | 11 | 8 | 6 |

![Runs that worked at each noise level, by test](../results/noise_seeds.png)

*Runs that worked at each noise level, by test. Each point is 10 noise patterns, and many curves overlap.*

![True and estimated speeds in one LQR swing-up with 0.1 deg of noise](../results/speed_estimates.png)

*True and estimated speeds in one LQR swing-up with 0.1 deg of noise. With the simple filter the arm itself shakes more, because the noisy speeds feed back into the torque.*

With the Kalman filter and 0.1 deg of noise, the median times stay close to the ideal ones. LQR settles from 5 deg in 0.90 s, against 0.88 s without noise.

### Encoder and motor

**The example encoder is fine enough.** At 8000 counts per turn, every run works with the Kalman filter. Each count below is out of 20: 10 balance starts within 5 deg and 10 swing-ups.

Runs that worked, out of 20, with a coarser encoder and no other noise.

| Speeds from | Counts per turn | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|---|
| Simple filter | 64 to 256 | 0 | 0 | 0 | 0 |
| Simple filter | 512 | 0 | 0 | 1 | 0 |
| Simple filter | 1024 | 18 | 18 | 18 | 17 |
| Simple filter | 8000 | 20 | 20 | 20 | 20 |
| Kalman filter | 64 | 0 | 0 | 0 | 0 |
| Kalman filter | 128 | 2 | 0 | 0 | 1 |
| Kalman filter | 256 | 0 | 0 | 1 | 0 |
| Kalman filter | 512 | 16 | 14 | 6 | 19 |
| Kalman filter | 1024 | 19 | 20 | 20 | 20 |
| Kalman filter | 8000 | 20 | 20 | 20 | 20 |

![Starts that worked with each encoder](../results/encoder_limit.png)

*Starts that worked with each encoder. Each point is 10 starts, and many curves overlap.*

With only 10 starts per test, a difference of one or two runs may be chance.

**The motor model does not stop any controller.** All 480 runs worked with the Kalman filter, 0.1 deg of noise and 8000 counts. The highest voltage was 7.41 V and the highest current was 9.38 A. The two back-EMF values gave almost the same times.

![Settling times with an ideal motor and with the motor model](../results/motor_seeds.png)

*Settling times with an ideal motor and with the motor model. Each dot is one noise pattern. No run failed.*

**The motor model changes only fuzzy's swing-up times much.** Fuzzy took 1.86 to 1.91 s with an ideal motor, but 1.48 to 8.25 s with the motor model. Its median rose from 1.88 to 2.91 s. The other medians changed by less than 0.1 s, and balance from 5 deg barely changed.

### Delay and friction

**The torque can arrive about 8 ms late.** From a 5 deg start, LQR and NMPC still settle within 2 deg at 9 ms, and PID and fuzzy at 8 ms. With more delay the arm wobbles, and later it falls.

**Longest delay that works from a 5 deg start, tested in 1 ms steps:**

| Result | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|
| Settles within 2 deg | 9 ms | 8 ms | 8 ms | 9 ms |
| Stays within 20 deg | 24 ms | 22 ms | 23 ms | 22 ms |

![Starts that settled within 2 deg, and starts that were still up at the end, for each delay](../results/delay.png)

*Starts that settled within 2 deg, and starts that were still up at the end, for each delay. The 20 deg limit for still being up is a test choice.*

**Dry friction makes the arm wobble before it makes it fall.** With 3 mN·m at both joints, no start settles within 2 deg. Up to 10 mN·m, most of the starts that work without friction still stay up.

Balance starts out of 50, settled within 2 deg / still up within 20 deg.

| Friction per joint | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|
| 0 mN·m | 33 / 33 | 34 / 34 | 33 / 33 | 38 / 38 |
| 1 mN·m | 33 / 33 | 19 / 34 | 33 / 33 | 37 / 37 |
| 2 mN·m | 33 / 33 | 12 / 34 | 32 / 32 | 37 / 37 |
| 3 mN·m | 0 / 33 | 0 / 34 | 0 / 32 | 0 / 37 |
| 10 mN·m | 0 / 32 | 0 / 33 | 0 / 32 | 0 / 37 |
| 20 mN·m | 0 / 10 | 0 / 0 | 0 / 7 | 0 / 4 |

- **PID is the most sensitive.** It drops from 34 to 19 starts at only 1 mN·m.
- **The elbow causes the wobble.** With 10 mN·m at the elbow alone, LQR's average angle error in the last second of a 5 deg start is 6.7 deg. With the same friction at the shoulder alone, it stays near zero. The motor can push against shoulder friction directly, but not against friction at the elbow.

![Starts that settled within 2 deg, and starts that were still up at the end, for each friction level](../results/friction.png)

*Starts that settled within 2 deg, and starts that were still up at the end, for each friction level.*

The delay and friction tests use ideal sensors and an ideal motor.

### Every effect at once

**All four controllers still work with every effect on.** This repeats the 150 starts from section 9 with these settings, chosen before running the test:

**Settings for the test with every effect on:**

| Setting | Value | Source |
|---|---|---|
| Angle noise | 0.1 deg | Assumed |
| Encoder | 8000 counts per turn | Example encoder |
| Speeds | Kalman filter | Choice |
| Motor | 24 V limit, back-EMF 0.210 V·s/rad | Example motor |
| Rotor inertia | 1.6e-4 kg·m² | Example motor |
| Torque delay | 2 ms | Assumed |
| Dry friction | 1 mN·m per joint | Assumed at the shoulder, example encoder's limit at the elbow |

Starts that worked and median times, in the ideal model and with every effect on.

| Test | Model | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|---|
| Balance, 100 starts | Ideal | 67 | 70 | 68 | 76 |
| Balance, 100 starts | All effects | 66 | 70 | 66 | 71 |
| Swing-up, 50 starts | Ideal | 50 | 50 | 50 | 50 |
| Swing-up, 50 starts | All effects | 50 | 50 | 49 | 50 |
| Swing-up, median time | Ideal | 2.12 s | 5.34 s | 1.84 s | 1.44 s |
| Swing-up, median time | All effects | 2.16 s | 5.55 s | 1.67 s | 1.51 s |

- **NMPC's lead almost disappears.** It balances from 71 of 100 starts, against 70 for PID.
- **One fuzzy swing-up fails.** It stays up, but does not settle within 2 deg in time. The other 199 swing-ups work.
- **The motor works harder.** From a 5 deg start, LQR's RMS torque over 5 s rises from 0.091 to 0.237 N·m, because it keeps reacting to noise.
- **The arm never comes fully to rest.** In those runs the average angle error in the last second is 0.14 to 0.15 deg for LQR, fuzzy and NMPC, and 0.40 deg for PID.

### Recovery map

**NMPC saves the most starting angles, 201 of 441.** PID saves 191, fuzzy 181 and LQR 179. The starts are at rest on an even grid, up to 40 deg for link 1 and 60 deg for link 2.

![Starting angles each controller can save, and how long it takes](../results/recovery_map.png)

*Starting angles each controller can save, and how long it takes. Gray means not saved.*

- **The shape is a diagonal band.** The arm is easiest to save when link 2 leans back over link 1, so the two angles have opposite signs.
- **With the arm straight, NMPC reaches further.** It saves leans up to 28 deg, and the others up to 24 deg. The grid steps by 4 deg.
- **NMPC alone saves 12 starts.** Only 2 starts are saved by another controller but not by NMPC.

This test uses the ideal model, and the motor cuts out if link 1 passes 90 deg. The percentages depend on the angle ranges chosen.

### Wrong parameters

**Balancing hardly suffers when the arm differs from the model, but swing-up does.** From a 5 deg start, every controller balances at least 98 of 100 arms, even with every parameter wrong by up to 30 percent. Swing-up is much more sensitive.

**Swing-ups that worked, out of 100 different arms:**

| Largest error in each parameter | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|
| 5 percent | 100 | 95 | 99 | 100 |
| 10 percent | 97 | 90 | 97 | 100 |
| 20 percent | 92 | 89 | 83 | 99 |
| 30 percent | 87 | 88 | 76 | 91 |

The controllers keep the original values. Only the true arm changes: both lengths, masses, centers of mass and inertias, and the viscous friction of the joints. Each changes independently within the range, except that both frictions change together, and all four controllers face the same 100 arms. The ranges are test choices, and the sensors and motor are ideal.

**NMPC swings up most reliably with a different arm.** Fuzzy is the least reliable at 20 and 30 percent. The test does not show why.

![Left and middle: all parameters wrong at once](../results/wrong_params.png)

*Left and middle: all parameters wrong at once. Right: swing-ups that worked with one wrong parameter. In its labels, len is a link's length, m its mass, r its center of mass and J its inertia, and friction is both joints together.*

One parameter was also changed at a time, with 40 values from 30 percent too low to 30 percent too high:

**Swing-ups that worked, out of 40, with one wrong parameter:**

| Wrong parameter | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|
| Link 1 length | 36 | 38 | 34 | 40 |
| Link 2 mass | 40 | 40 | 37 | 40 |
| Link 1 center of mass | 39 | 38 | 40 | 40 |
| Link 2 center of mass | 40 | 40 | 38 | 40 |
| Link 1 mass, link 2 length, both inertias, friction | 40 | 40 | 40 | 40 |

**Link 1's length matters most.** NMPC works with every single wrong value that was tried.

## 13. Automatic tests and the app

### Automatic tests

**One command runs the main checks and stops with an error if any of them fails.** On December 29, with the new friction and swing-up gains, `run_all_checks` passed 3 of 3 in Wesley's MATLAB, with 21 PASS lines in total.

**Results of the automatic tests in Wesley's MATLAB:**

| Check | What it covers | Passed |
|---|---|---|
| `quick_check` | All four controllers, the energy check and Simulink | 10 of 10 |
| `validate_plant` | Equations, energy and stability of the plant | 6 of 6 |
| `check_lqr` | Linear model, balance and push | 5 of 5 |

It also counts the PASS lines, so a check that stops early or skips Simulink counts as a failure. The results are the same as the earlier ones in this report.

**The same checks also pass on GitHub.** They run on GitHub's computers after each push that changes the MATLAB or Simulink code. The first run, [on December 28](https://github.com/honwesley/pendubot/actions/runs/52252998122), passed all 21 checks in about 3 minutes, with MATLAB R2026b. The new model [also passed all 21](https://github.com/honwesley/pendubot/actions/runs/52603134746) on December 29, in 3.5 minutes.

**The tests also catch a mistake.** On a separate test branch, the LQR gain was cut to 30 percent on purpose, and [the GitHub run failed as it should](https://github.com/honwesley/pendubot/actions/runs/52253657785). Three of the 21 checks failed, all of them LQR settling times. The arm settled sooner than expected in those runs, but the tests compare with the known results, so any change counts as a failure. Two starts are not enough to call the weaker gain better.

The longer tests, such as the 150-start comparison and the app check, only run in MATLAB on Wesley's computer.

### Everything from a fresh download

**A new download from GitHub works without anything else from Wesley's folder.** On December 29, `versions/check_fresh_download.m` downloaded the project into an empty folder and ran it in Wesley's MATLAB. All 23 scripts passed in 11 minutes.

- **What ran:** the plant, the controllers, Simulink, Simscape, the comparison over 150 starts, the added mass, the learned controller, the app and the videos.
- **The numbers did not change.** Every table and exported gain that the scripts write is identical to the one on GitHub.
- **Checked in the cloud, on the same version:** the MuJoCo checks and video, the push test of the C code and the web demo.
- **What this does not cover.** It was a new folder on the same Mac, not another computer. The long realistic tests from section 12 and the tuned gains were not run again.

### MATLAB app

**The app runs any of the four controllers with sliders.** You can set the starting angle, a push on joint 2, an unknown tip mass, the torque limit and the run length, then watch the arm move. Start it with `pendubot_app`. It uses the ideal model, without the effects from section 12.

![The app after an 8 s LQR swing-up](../results/app.png)

*The app after an 8 s LQR swing-up.*

**The app gives exactly the same results as the scripts.** `check_app` pressed the app's Run button and compared every angle, speed and torque with a direct run. All 8 comparisons matched.

**Time to stay within 2 deg, the same in the app and the scripts:**

| Test | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|
| Swing-up from hanging | 2.27 s | 5.32 s | 1.88 s | 1.41 s |
| Balance with changed settings | 1.65 s | 3.78 s | 1.69 s | 1.64 s |

The second test starts at a 10 deg lean and pushes joint 2 with 0.05 N·m at 1 s. It also adds 0.1 kg to the tip without telling the controller, and lowers the torque limit to 2 N·m.

## 14. MuJoCo simulation

**MuJoCo gives the same motion as MATLAB, and all four controllers work in it.** MuJoCo is a separate physics simulator. It works out the motion from the masses and joints in a model file, so it checks the equations in this report without using them. Joyce built the model and wrote the checks.

**These numbers come from a cloud run of Joyce's code** on December 29, 2026, with MuJoCo 4.2.0, not from Wesley's computer. The run was repeated with the new friction and swing-up gains. The MATLAB values next to them are the ones from the earlier sections.

### The model

The file `mujoco/pendubot.xml` has two links on two hinges, with the motor on the shoulder only. It uses the same angles and the same numbers as `matlab/params.m`. The masses, inertias, friction and torque limit are still assumptions.

**Settings of the MuJoCo model:**

| Setting | Value |
|---|---|
| Length of each link | 0.2794 m |
| Mass of each link | 0.2433 kg |
| Inertia of each link about its center | 0.001583 kg·m² |
| Shoulder friction | 0.002 N·m·s/rad |
| Elbow friction | 0.0014 N·m·s/rad |
| Torque limit | 3 N·m |
| Time step | 1 ms, fourth-order Runge-Kutta |

![The arm in MuJoCo: hanging, leaning and upright](figures/mujoco_arm.png)

*The arm in MuJoCo: hanging, leaning and upright. Link 1 is blue and link 2 is orange.*

### Check against the MATLAB plant

**Both checks passed.** Joyce exported the reference values from the MATLAB plant, and `mujoco/check_plant.py` compares MuJoCo with them.

**MuJoCo against the MATLAB plant:**

| Check | Largest difference | Limit |
|---|---|---|
| Accelerations in 1,000 random states | 7.8e-10, relative | 1e-6 |
| Final state after a 2 s fall with no torque | 2.0e-7 rad or rad/s | 1e-5 |

The random states cover all angles, speeds up to 5 rad/s and torques up to 3 N·m. Over the whole fall, no angle or speed differs by more than 3.1e-7 rad or rad/s.

![The same fall in MATLAB and MuJoCo, from 0.3 rad and 0.2 rad](figures/mujoco_free_fall.png)

*The same fall in MATLAB and MuJoCo, from 0.3 rad and 0.2 rad. The curves lie on top of each other. Link 2 is measured from link 1.*

**The check also catches small mistakes.** With both masses changed by only 0.01 percent, all 1,000 acceleration cases failed. With the friction 5 percent too high, all 1,000 failed too.

### Controllers

**All four controllers swing up, balance and recover from the push, with the same times as MATLAB.** These runs use Joyce's finished C code from `firmware/` (section 18). It runs here in double precision, with the new gains computed in Python from the same settings as in MATLAB.

Time to stay within 2 deg of upright. The push time counts from the end of the push.

| Test | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|
| Swing-up, MuJoCo | 2.27 s | 5.32 s | 1.88 s | 1.41 s |
| Swing-up, MATLAB | 2.27 s | 5.32 s | 1.88 s | 1.41 s |
| Push, MuJoCo | 0.76 s | 2.04 s | 0.79 s | 0.77 s |
| Push, MATLAB | 0.76 s | 2.04 s | 0.79 s | 0.77 s |

A separate LQR test uses the gain from MATLAB instead of the C code. From a 5 deg lean it settles in 0.88 s, also the same as in MATLAB.

![Swing-up in MuJoCo with each controller](figures/mujoco_swingup.png)

*Swing-up in MuJoCo with each controller. The dashed line marks when both links stay within 2 deg. Link 2 is measured from link 1, and its line breaks where the angle passes 180 deg.*

**Matching times do not show how a real arm would behave.** MuJoCo was given the same assumed masses, friction and time step as MATLAB. The match supports the equations and the code, not the assumed values.

### Video

**The video shows all four controllers side by side**, each in one continuous run: swing-up, balance, then a 0.05 N·m push on joint 2 from 8.0 to 8.1 s. [Watch it here](../results/mujoco_swingup.mp4). It was made by `mujoco/record_video.py`. It plays in real time. Like the runs above, it uses the C controllers and the assumed masses, friction and torque limit, and it was recorded in the cloud.

![One frame of the video, 0.9 s into the swing-up](figures/mujoco_video.png)

*One frame of the video, 0.9 s into the swing-up.*

The swing-up times are the same as in the table. After the push, LQR, fuzzy and NMPC also take the same times. PID takes 2.08 s instead of 2.04 s, because this run doesn't start at rest: PID is still settling from the swing-up when the push comes.

## 15. 3D model and stress check

**A 3D model built from the CAD moves the same way as the equations, and link 1 is far stronger than the simulated loads need.** The first part ran in Wesley's MATLAB. The stress calculation uses loads from Wesley's MATLAB, but was run in Python.

### 3D model in Simscape Multibody

Simscape Multibody is MATLAB's own tool for simulating connected parts. The model combines the CAD shapes, two joints and the same controller block as the Simulink model. **The CAD shapes are only for looks.** The masses still come from `matlab/params.m`, so they are assumptions here too.

![The arm in Simscape Multibody during the swing-up, 1.00 s after the start](figures/simscape_arm.png)

*The arm in Simscape Multibody during the swing-up, 1.00 s after the start.*

**All 7 checks passed.** Two of them repeat a 2 s fall with the motor off, from 0.3 rad and 0.2 rad. The other five are from a 10 s LQR swing-up from hanging.

**Simscape against the project's equations in MATLAB:**

| Check | Result | Limit |
|---|---|---|
| Fall with solid-bar masses, largest angle difference | 1.1e-6 rad | 1e-4 rad |
| Fall with CAD masses, largest angle difference | 2.0e-8 rad | 1e-4 rad |
| Swing-up, largest angle difference in the first second | 1.3e-6 rad | 1e-3 rad |
| Swing-up, difference in time to stay within 2 deg | 0 s | 0.02 s |
| Swing-up, final angle error | 3.0e-13 deg | 0.1 deg |
| Swing-up, torque over the 3 N·m limit | 0 N·m | 1e-9 N·m |
| Swing-up, ends in balance mode | Yes | Yes |

Both versions stay within 2 deg from 2.271 s. The [video](../results/simscape_swingup.mp4) shows the first 6 s with the CAD arm.

![The 2 s fall in Simscape and from the equations, with both sets of masses](../results/simscape_fall.png)

*The 2 s fall in Simscape and from the equations, with both sets of masses. The curves lie on top of each other.*

![LQR swing-up in Simscape and in plain MATLAB](../results/simscape_swingup.png)

*LQR swing-up in Simscape and in plain MATLAB. The torque is from Simscape.*

### Loads on link 1

`matlab/link_loads.m` works out the forces in the arm from the simulated motion, over 8 s runs. It covers a swing-up with each controller, and a fall from 5 deg with the motor off.

Largest loads on link 1 with the solid-bar masses. Forces are in N, and bending and twist in N·m.

| Run | Elbow force | Pull | Bending in plane | Bending out of plane | Twist |
|---|---|---|---|---|---|
| LQR | 23.8 | 24.3 | 3.02 | 0.320 | 0.119 |
| PID | 18.2 | 17.2 | 3.02 | 0.234 | 0.124 |
| Fuzzy | 8.6 | 7.7 | 3.00 | 0.124 | 0.085 |
| NMPC | 9.5 | 5.6 | 2.64 | 0.098 | 0.095 |
| Fall, motor off | 47.7 | 58.0 | 0.36 | 0.685 | 0.095 |

**A fall pulls on the arm harder than any controller does.** The elbow force reaches 47.7 N in the fall, against at most 23.8 N in the swing-ups. That force also bends link 1 out of its plane, because link 2 sits 14.35 mm in front of it. In the swing-ups, the motor torque causes most of the bending.

![Elbow force in each run](../results/link_loads.png)

*Elbow force in each run. With the CAD masses only LQR and the fall were run, because PID was not tuned for them.*

### Stress in link 1

The largest value of each load was used, as if they all happened at the same moment. That overestimates the stress in these runs. A hand calculation for a plain bar was compared with a finite element model of the CAD link, which splits the part into small pieces and includes its holes. The columns are for the two sets of masses, and the plain bar has no holes, so it has no value there.

**Stress in link 1 in MPa, by hand and with finite elements (FE):**

| Stress | Solid bar, hand | Solid bar, FE | CAD, hand | CAD, FE |
|---|---|---|---|---|
| Pull, mid-link | 0.18 | 0.18 | 0.21 | 0.21 |
| Bending in plane, mid-link | 1.10 | 1.10 | 1.07 | 1.07 |
| Bending out of plane, mid-link | 2.01 | 2.01 | 1.99 | 1.99 |
| Highest, at a screw hole | None | 8.1 | None | 8.2 |
| Yield divided by highest | None | 30 | None | 29 |

**The highest stress is 8.2 MPa, about 29 times below the yield strength.** That is with the CAD masses. With the solid-bar masses it is 8.1 MPa. Yield is where aluminum starts to bend permanently. The 240 MPa used here is a published minimum for 6061-T6. Four meshes gave 7.6, 7.9, 8.1 and 8.2 MPa as the pieces at the holes got smaller, and the last step changed the peak by less than 1 percent.

![Stress in link 1](../results/link_fea.png)

*Stress in link 1. The highest values are at the screw holes. The two color scales are different.*

**This is an estimate for link 1 only.** It has these limits:

- Link 2, the shafts, the screws and the stand were not checked.
- Screw contact and tightening, impacts and fatigue were left out.
- The masses and the 8 mm gap between the links are assumed.
- Only one fall was simulated for each set of masses. Another start could load the link more.

## 16. Reinforcement learning controller

**A fifth controller learned by trial and error, and it balanced from every test start, both under ideal conditions and with every realistic effect on.** This is reinforcement learning (RL): a program tries torques in the simulation, gets a score for each step, and slowly learns what scores well. It was trained in the MuJoCo model on a cloud computer. The results below are from Wesley's MATLAB.

### How it works

**One small neural network does both the swing-up and the balancing.** It reads the angles and speeds and gives a torque. It uses no equations of motion, no LQR gain and no switching rule.

**Training setup:**

| Setting | Value |
|---|---|
| Method | Soft actor-critic (SAC), from the Stable-Baselines3 library |
| Input | Sine and cosine of both angles, and both speeds |
| Output | One torque, limited to 3 N·m |
| Control step | A new torque every 10 ms |
| Network | Two hidden layers of 64, with 4,673 numbers in total |
| Training starts | 50 percent near hanging, 30 percent near upright, 20 percent anywhere |
| Training length | 400,000 steps, about 36 minutes |
| Seeds | Three separate trainings, numbered 1 to 3 |

LQR, PID and fuzzy give a new torque every 1 ms, and NMPC solves every 10 ms. The score for each step is

```math
r=0.3\,\frac{1+c}{2}+0.3\,e^{-(d/0.5)^2}+0.4\,e^{-d/0.05}-0.01\,a^2
```

Here $`c=\tfrac12\left(\cos q_1+\cos(q_1+q_2)\right)`$ is the height of the arm, from $`-1`$ hanging to $`1`$ upright. The distance from resting upright is $`d=\sqrt{q_1^2+q_2^2+(0.1\,\dot q_1)^2+(0.1\,\dot q_2)^2}`$, and $`a`$ is the torque divided by 3 N·m. The first two terms reward getting up, the third rewards being very close to upright, and the last one discourages large torques.

Every 10,000 steps the network was tested from 60 separate starts, and the best version was kept. A short trial training came first. After it, the rule for picking the best version was changed to include the steady error, and all networks were trained again from scratch.

### Results

![Training of all six networks](../results/rl_training.png)

*Training of all six networks. The three that only balance were a first step.*

**Three networks that only balance came first.** They trained for 250,000 steps, 22 to 24 minutes each. Their training was much less steady, and they came to rest 0.01 to 0.9 deg from upright. The networks that also swing up replaced them, so they are not in the comparison.

**All three trainings balanced from all 150 starts.** These are the same starts, run lengths and rules as in the comparison of the other four controllers. **The networks were trained before the elbow had friction, and they were not trained again.** They are only tested with it.

The same 150 starts for all controllers. Times are until both links stay within 2 deg, over the starts each one balanced.

| Controller | Near upright, balanced | Median | Slowest | Near hanging, balanced | Median | Slowest |
|---|---|---|---|---|---|---|
| RL, seed 1 | 100 of 100 | 0.93 s | 1.51 s | 50 of 50 | 0.97 s | 1.06 s |
| RL, seed 2 | 100 of 100 | 0.96 s | 1.43 s | 50 of 50 | 0.99 s | 1.09 s |
| RL, seed 3 | 100 of 100 | 0.91 s | 1.62 s | 50 of 50 | 1.00 s | 1.14 s |
| LQR | 67 of 100 | 1.04 s | 1.31 s | 50 of 50 | 2.12 s | 2.67 s |
| PID | 70 of 100 | 3.14 s | 4.27 s | 50 of 50 | 5.34 s | 5.65 s |
| Fuzzy | 68 of 100 | 1.04 s | 1.24 s | 50 of 50 | 1.84 s | 2.66 s |
| NMPC | 76 of 100 | 1.07 s | 1.72 s | 50 of 50 | 1.44 s | 1.85 s |

![Share of starts balanced over time](../results/rl_comparison.png)

*Share of starts balanced over time. The three black lines are the three RL trainings.*

**It is also faster in the three standard tests, but it does not come to rest as exactly.** It stops 0.02 to 0.05 deg from upright, while LQR, fuzzy and NMPC end within 0.0001 deg after the 5 deg start. PID was still 0.47 deg off on average at the end of that test.

The three standard tests. Times are until both links stay within 2 deg.

| Test | RL, seed 1 | RL, seed 2 | RL, seed 3 | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|---|---|---|
| 5 deg start | 0.49 s | 0.57 s | 0.40 s | 0.88 s | 2.47 s | 0.92 s | 0.88 s |
| Push on joint 2 | 0.39 s | 0.40 s | 0.27 s | 0.76 s | 2.04 s | 0.79 s | 0.77 s |
| Swing-up from hanging | 0.98 s | 1.02 s | 0.97 s | 2.27 s | 5.32 s | 1.88 s | 1.41 s |

The networks were trained in MuJoCo but work the same on the MATLAB equations. A Python run of the same tests on both gave the same numbers in the first version.

### Realistic tests

**The learned controller also took the realistic tests, and it did best with every effect on at once.** These are the tests from section 12, with the same settings, in Wesley's MATLAB. The other four use their default gains.

Realistic tests of the learned controller. Settled means within 2 deg for at least the last 0.5 s.

| Test | Seed 1 | Seed 2 | Seed 3 | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|---|---|---|
| All effects, 100 starts near upright | 100 | 100 | 100 | 66 | 70 | 66 | 71 |
| All effects, 50 swing-ups | 50 | 50 | 50 | 50 | 50 | 49 | 50 |
| All effects, median swing-up | 0.99 s | 1.02 s | 1.10 s | 2.16 s | 5.55 s | 1.67 s | 1.51 s |
| Recovery map, 441 starts | 441 | 441 | 441 | 179 | 191 | 181 | 201 |
| Longest delay that still settles | 8 ms | 7 ms | 8 ms | 9 ms | 8 ms | 8 ms | 9 ms |
| Longest delay that stays up | 18 ms | 16 ms | 16 ms | 24 ms | 22 ms | 23 ms | 22 ms |
| Arm 20 percent wrong, balance, of 100 | 97 | 95 | 95 | 100 | 100 | 100 | 100 |
| Arm 20 percent wrong, swing-up, of 100 | 96 | 96 | 95 | 92 | 89 | 83 | 99 |
| Arm 30 percent wrong, balance, of 100 | 85 | 79 | 85 | 98 | 100 | 98 | 98 |
| Arm 30 percent wrong, swing-up, of 100 | 80 | 78 | 82 | 87 | 88 | 76 | 91 |
| 0.1 deg noise, simple filter, of 30 | 0 | 0 | 0 | 30 | 30 | 30 | 30 |
| 0.1 deg noise, Kalman filter, of 30 | 30 | 30 | 30 | 30 | 30 | 30 | 30 |
| 0.5 deg noise, Kalman filter, of 30 | 13 | 13 | 13 | 27 | 25 | 27 | 27 |

![The learned controller in the realistic tests](../results/rl_section8.png)

*The learned controller in the realistic tests. The three black lines are the three trainings.*

**Where it is better:**
- **Everything at once.** It balanced from all 100 starts, against 66 to 71 for the others. A few swing-ups settled late: the slowest took 1.2, 9.3 and 6.0 s for the three trainings.
- **Large leans.** It saved all 441 starts of the recovery map, against 179 to 201.

**Where it is weaker:**
- **Late torque.** With a 20 ms delay it fell from all 50 starts near upright. The others still held between 46 and 72 percent of them up.
- **Balancing a different arm.** With every parameter wrong by up to 30 percent, it balanced 79 to 85 of 100 arms, against at least 98 for the others.
- **Noisy speeds.** With the simple speed filter it never settled within 2 deg, even at the lowest noise, though it stayed up at 0.05 and 0.1 deg. With the Kalman filter it settled in all 30 runs at 0.1 deg and in 28 of 30 at 0.2 deg.

It worked in all 80 runs with the motor model in each training, and in all 20 runs with 8000 encoder counts and the Kalman filter. With dry friction it settled in every run up to 2 mN·m per joint. At 3 mN·m one training settled in 21 of 50 balance starts and the other two in none, but every run stayed up.

![Time to settle from each starting angle, from rest](../results/rl_recovery_map.png)

*Time to settle from each starting angle, from rest. All three trainings saved every start.*

### Limits of this comparison

- **The test suits the network.** It trained on random starts from ranges that include this test's starts, though never on the test starts themselves. The default gains of the other four were not tuned for these starts. Section 17 compares tuned ones.
- **It was trained on one ideal arm**, without noise, delay or any elbow friction. Training with those effects might help where it is weaker, but this was not tried.
- **Nothing proves that it always works.** The network gives no guarantee for starts that were not tested. The LQR design at least has a stability check near upright.
- **The arm is still assumed**, with the same masses, friction and 3 N·m limit as everywhere else in this report.

## 17. Tuned gains

**The default gains came from the portfolio demo or were first choices.** So the comparison in section 9 shows those settings, not the best each controller can do. Here each controller gets its own tuned gains and takes the same tests again. No control law changed, only the constants.

### How they were tuned

**The goal was the shortest settling time that keeps most of the robustness.** A computer search in a fast copy of the MATLAB model tried many gains, mainly with CMA-ES (a random search that learns from its best tries). Each controller got its own swing-up gains, balance gains and switching limits. Even faster gains exist for LQR and fuzzy, but they failed with a late torque or a small unknown mass, so they were left out.

**The gains were picked on other starts than the test.** One limit: an earlier tuned set took the same tests, so the test was not completely unseen. The results below come from Wesley's MATLAB, with the default and the tuned gains on the same arm.

### Results

**Default gains, then tuned gains:**

| Test | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|
| Median swing-up, 50 starts | 2.12, 1.56 s | 5.34, 1.46 s | 1.84, 1.46 s | 1.44, 1.00 s |
| Slowest swing-up, 50 starts | 2.67, 6.39 s | 5.65, 3.76 s | 2.66, 4.66 s | 1.85, 1.62 s |
| Most link 2 turns, 50 starts | 1.2, 9.4 | 1.1, 5.0 | 2.0, 6.9 | 0.6, 1.3 |
| Median swing-up, 100 fast starts | 2.51, 1.71 s | 5.21, 1.75 s | 2.49, 1.66 s | 2.01, 1.18 s |
| Most link 2 turns, 100 fast starts | 18.8, 15.5 | 18.8, 9.7 | 18.8, 6.3 | 18.8, 4.0 |
| Balance starts saved, of 100 | 67, 66 | 70, 66 | 68, 66 | 76, 85 |
| Balance starts saved, all effects on, of 100 | 66, 65 | 70, 65 | 66, 65 | 71, 80 |
| Torque travel, balance, all effects on [N·m] | 183, 117 | 181, 59 | 307, 174 | 174, 118 |
| Balance, 20 ms delay, still up, of 50 | 23, 23 | 36, 32 | 23, 21 | 32, 18 |
| Swing-ups, arm up to 30 percent off, of 50 | 43, 47 | 45, 48 | 36, 46 | 46, 46 |

Every swing-up from the 50 and the 100 starts works with both sets of gains. The fast starts begin at any angle, with speeds up to 10 and 20 rad/s. Torque travel adds up every change of the torque, so a smaller number means a smoother torque.

![Share of starts balanced over time](../results/tuned.png)

*Share of starts balanced over time. Dotted lines are the default gains, solid lines the tuned ones.*

**What got better:**

- **All four swing up faster on a typical start.** PID gains the most, from 5.34 to 1.46 s. NMPC is still the fastest, at 1.00 s.
- **NMPC balances from 9 more starts**, with and without the realistic effects.
- **The balancing torque is smoother for all four**, by 32 to 67 percent with every realistic effect on.
- **Swing-up copes better with a different arm** for LQR, PID and fuzzy. NMPC stays the same.

**What it costs:**

- **The worst runs of LQR and fuzzy are slower.** LQR's slowest swing-up near hanging goes from 2.67 to 6.39 s, and fuzzy's from 2.66 to 4.66 s.
- **Link 2 can spin more when the arm starts near hanging**, for all four. LQR's worst run has 9.4 turns instead of 1.2. From the fast starts it spins less than before.
- **PID saves 4 fewer balance starts**, 66 instead of 70. LQR loses 1 and fuzzy 2.
- **NMPC copes much worse with a late torque.** With a 20 ms delay it stays up from 18 of 50 starts instead of 32. PID drops from 36 to 32.
- **PID finishes less exactly.** From hanging, its average error at the end is 0.72 deg instead of 0.11 deg, because its integral term is weaker.

### Controller constants

**These are the constants for the C code.** The file `docs/CONTROLLER_CONSTANTS.md` lists them with their names in C, and the folder `firmware/tuned/` has one ready header file per controller, so nothing has to be typed by hand. The arm constants are in section 2.

**Swing-up gains:**

| Constant | Default, all four | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|---|
| $`k_p`$ [1/s²] | 4 | 3.44 | 22.1 | 4.38 | 7.09 |
| $`k_d`$ [1/s] | 1.6 | 16.8 | 18.5 | 25.5 | 11.6 |
| $`k_e`$ | 4.6 | 232 | 77.9 | 104 | 35.2 |
| $`k_x`$ | 3 | 17.5 | 15.1 | 19.6 | 7.69 |
| Kick [rad/s²] | 8 | 3.26 | 13 | 11.2 | 4.27 |

Balance weights and switching limits. The look-ahead takes 2 ms steps.

| Constant | Default, all four | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|---|
| $`Q`$, $`q_1`$ | 10 | 15.2 | 6.43 | 6 | 14.2 |
| $`Q`$, $`q_2`$ | 40 | 12.9 | 11 | 18.8 | 93.2 |
| $`Q`$, $`\dot q_1`$ | 1 | 0.25 | 0.292 | 0.222 | 0.355 |
| $`Q`$, $`\dot q_2`$ | 1 | 0.464 | 0.201 | 0.324 | 0.583 |
| $`R`$ | 2 | 2 | 2 | 2 | 6 |
| Start balancing below $`V`$ | 40 | 31.8 | 42.2 | 75.3 | 229 |
| Give up above $`V`$ | 120 | 31.8 | 42.2 | 75.3 | 806 |
| Look-ahead | 0.4 s | 0.56 s | 0.24 s | 0.64 s | 0.24 s |

**State gains $`K`$:**

| Set | $`K_1`$ | $`K_2`$ | $`K_3`$ | $`K_4`$ |
|---|---|---|---|---|
| Default, all four | -30.2959 | -26.1972 | -6.68022 | -3.50323 |
| Tuned LQR | -21.1204 | -18.2413 | -4.63595 | -2.42807 |
| Tuned PID | -16.8042 | -14.6876 | -3.71995 | -1.92041 |
| Tuned fuzzy | -19.7951 | -17.1348 | -4.36896 | -2.25031 |
| Tuned NMPC, inner gain | -15.5 | -17.4 | -3.41 | -2.05 |

**PID gains:**

| Gain | Default | Tuned |
|---|---|---|
| $`k_{p1}`$ | 3.2789 | 1.1 |
| $`k_{d1}`$ | 2.58753 | 1.09 |
| $`k_{p2}`$ | 25.21231 | 10.1 |
| $`k_{d2}`$ | 3.42211 | 1.35 |
| $`k_i`$ | 2.0 | 0.0679 |

- **The fuzzy scale** goes from 30 to 114 N·m.
- **The limits on $`V`$ can't be compared between controllers.** Each one has its own $`Q`$ and $`R`$, so $`V`$ is measured differently.
- **PID does not use $`K`$ for its torque.** Its $`Q`$, $`R`$ and $`K`$ only decide when it takes over.
- **NMPC's inner gain was searched for directly.** It is not the LQR gain for its $`Q`$ and $`R`$, so it should not be computed again from them.
- **These stay the same:** the fuzzy rule table, the PID integral limit, and the NMPC settings from section 8.
- **The look-ahead changes the work for the chip.** LQR and fuzzy look further ahead than with the default gains, so they need more time. PID and NMPC need less.
- **The gains fit this assumed arm.** With other masses or friction, they should be tuned again.

## 18. Controllers in C

**Joyce wrote all four controllers in C, and they give the same torques as the MATLAB code.** They also run correctly on an emulated version of the board's chip. NMPC is the exception on timing: it is too slow for a 1 ms control step. Nothing here ran on a real chip.

**Where the numbers come from.** The computer tests ran in Wesley's MATLAB on December 29, 2026, with the default gains, and all six passed. The full output is in `results/section9_checks.txt`. The emulator tests and instruction counts are cloud runs from the same day, with Renode 1.16.1.

### The same controller in C

The code in `firmware/src/pendubot_control.c` covers the swing-up, the switching and all four balance controllers. It uses single precision, because that is what the chip calculates quickly.

C code in single precision against MATLAB, one control step from random states

| Controller | States | Largest torque difference | Limit |
|---|---|---|---|
| LQR | 1,000 | 2.3e-6 N·m | 1e-4 N·m |
| PID | 1,000 | 3.6e-6 N·m | 1e-4 N·m |
| Fuzzy | 1,000 | 4.0e-6 N·m | 1e-4 N·m |
| NMPC | 240 | 0.014 N·m | 0.03 N·m, for 97 percent of states |

The chosen mode, swing-up or balance, was the same in every state. In double precision the largest difference is 1.9e-10 N·m.

**NMPC has a looser limit, because it is sensitive near some states.** There, a tiny change makes its optimizer pick another plan, in double precision too. All 240 states in the MATLAB run were within 0.03 N·m. In a cloud test of 20,000 states, 0.6 percent were over it, by up to 1.8 N·m.

**The full swing-up also matches MATLAB.** It takes 2.261, 5.315, 1.873 and 1.397 s for LQR, PID, fuzzy and NMPC. Section 19 compares all versions of the model.

### Faster versions for the chip

The normal build copies MATLAB, but its look-ahead before balancing is too slow for the chip. The faster versions take fewer, longer steps over the same 0.4 s.

**All 240 runs from random starts balanced.** Those are 20 starts for each controller with each look-ahead.

Swing-up from 20 random starts near hanging: median time, with the slowest in brackets

| Look-ahead step | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|
| 2 ms, normal | 2.03 s (2.54) | 5.23 s (5.58) | 1.81 s (2.55) | 1.38 s (1.75) |
| 5 ms | 2.00 s (2.53) | 5.22 s (5.53) | 1.81 s (2.50) | 1.40 s (1.75) |
| 10 ms, fast | 2.16 s (6.92) | 5.30 s (8.11) | 1.81 s (2.25) | 1.45 s (1.96) |

- **The fast look-ahead makes the slowest LQR and PID runs longer.** They sometimes switch to balance too early, fall back to swing-up and try again.
- **Fuzzy does not copy MATLAB with the fast look-ahead.** From hanging it switches at another moment and settles in 1.716 s, 0.16 s sooner than MATLAB. Its test limit is therefore 0.2 s instead of 0.05 s.
- **NMPC also works with one optimizer step instead of three.** It balanced from all 20 starts, with a median of 1.71 s and a slowest run of 2.19 s. It recovers from a push on link 2 in 0.77 s with either setting.

### On the emulated chip

The chip is the STM32F407 from section 11, emulated in Renode. Recorded states go in, and the torques come back.

Emulator tests (cloud run). The difference is against the same C code on a computer.

| Test | Controllers | Passed | Largest difference |
|---|---|---|---|
| Over the serial port | All four | 42 of 42 | 0.0037 N·m |
| 1 kHz timer, fast look-ahead | LQR, PID, fuzzy | 36 of 36 | 7.2e-7 N·m |

### Is it fast enough?

At 168 MHz, the chip has 168,000 clock cycles for each 1 ms step. The emulator counts instructions, and a real chip usually needs at least one cycle for each. **These counts are not measured times.**

**Emulated instructions for the slowest parts:**

| Work | Normal version | Faster version | Available |
|---|---|---|---|
| Look-ahead before balancing | 275,000 to 384,000 | 56,000 to 78,000 | 168,000 in 1 ms |
| One NMPC solve | 4.86 million | 1.39 million | 1.68 million in 10 ms |

- **LQR, PID and fuzzy fit in 1 ms** with the fast look-ahead, by this count.
- **NMPC does not fit in one 1 ms step.** One solve takes about 8 times too many instructions, so it was left out of the timer test. It would need to be spread over the 10 ms between plans, which leaves little room to spare.

### What was not tested

- Recorded states were sent to the emulated chip. It did not control a moving arm in a closed loop.
- There is no code for the encoders, the motor driver or the emergency stop. The outline does not ask for it.

## 19. The same test in every version

**Every version of the model gives the same swing-up.** One test starts the arm hanging and runs each controller for 10 s, with the default gains, in every version made in this project. Against MATLAB from the same start, the largest difference in time to stay within 2 deg is 0.006 s. The limit is 0.05 s, which is a test choice.

**Swing-up from hanging, time to stay within 2 deg:**

| Version | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|
| MATLAB | 2.271 s | 5.320 s | 1.876 s | 1.412 s |
| Simulink | 2.271 s | 5.320 s | 1.876 s | 1.412 s |
| Simscape | 2.271 s | 5.320 s | 1.876 s | 1.412 s |
| MuJoCo | 2.271 s | 5.320 s | 1.876 s | 1.412 s |
| C, double precision | 2.271 s | 5.320 s | 1.876 s | 1.412 s |
| MATLAB, rounded start | 2.261 s | 5.315 s | 1.873 s | 1.403 s |
| C, single precision | 2.261 s | 5.315 s | 1.873 s | 1.397 s |
| C, fast chip settings | 2.261 s | 5.315 s | 1.716 s | 1.409 s |

![Angle of link 1 in every version](../results/versions.png)

*Angle of link 1 in every version. The lines lie on top of each other. The learned controller was run in MATLAB and MuJoCo only.*

- **The rounded start explains the small shift in single precision.** Rounding puts the hanging angle slightly past straight down, so the first push goes the other way. The single-precision C code is therefore compared with MATLAB from the same rounded start.
- **The angles agree too.** In the first second they differ by at most 0.0019 rad.
- **The fast chip settings are not counted in those limits.** With them, fuzzy settles 0.157 s earlier, because the shorter look-ahead makes it swing up differently.
- **The learned controller also agrees.** Its three trainings take 0.983, 1.020 and 0.967 s in both MATLAB and MuJoCo.

**Where the numbers come from.** MuJoCo ran on a cloud computer. Everything else ran on Wesley's Mac on December 29, 2026, with MATLAB R2026b.

**This does not show how a real arm would behave.** Simulink and Simscape run the MATLAB controllers, and MuJoCo runs the C ones. All versions use the same assumed masses, friction and torque limit. The test checks the arm models and the translation to C.

## 20. What is still open

**This report describes version 1.0.** Sections 16 to 19 of [the outline](../OUTLINE.md) are done: the poster, the slides, this report, the final checks and the launch video. What is left stays on the computer and comes later. The [web demo on the portfolio site](https://honwesley.github.io/honwesley-portfolio/projects/pendubot.html) may still show the older model until the new version is installed.

| Outline section | Work | Who |
|---|---|---|
| 2.3 | Optional: rerun with the CAD draft masses, to see how much they matter | Not assigned |
| 15 | Put the new web demo, ready in `web/`, on the portfolio site | Wesley |
| 20.1 | Portfolio page with the video and the final write-up | Wesley |

## A. Files and how to run them

### Scripts

Run the first group from `matlab/`, the second from `simulink/`, and `compare_rl` from `rl/`. They need MATLAB with Simulink and Control System Toolbox, and `test_simscape` also needs Simscape Multibody. Every PASS line passed on Wesley's computer. The first run of `check_friction` with the new model showed one FAIL, because its own energy check left out the elbow friction. That was fixed, and the second run passed with the same results.

**Test scripts and what they check:**

| Script | What it checks | PASS lines |
|---|---|---|
| `quick_check` | One-minute check of the whole project | 10 |
| `validate_plant` | Equations, energy and stability of the plant | 6 |
| `check_swingup` | Swing-up from hanging | 1 |
| `check_random_starts` | Swing-up from 20 random starts | 1 |
| `check_lqr` | Linear model, LQR weights, balance and push | 5 |
| `check_controllers` | LQR, PID and fuzzy on the same tests | 9 |
| `check_nmpc` | NMPC tests, larger leans and solve times | 4 |
| `compare_controllers` | All four over 150 starts | None |
| `check_added_mass` | All four with an unknown mass on link 2 | 1 |
| `make_videos` | Final runs, and saves the six final videos | 4 |
| `check_noise_seeds` | Angle noise, repeated | None |
| `check_encoder_limit` | Coarser encoders | None |
| `check_motor_seeds` | Motor model, repeated | None |
| `check_delay` | Late torque | 2 |
| `check_friction` | Dry friction | 2 |
| `compare_controllers_real` | All four with every effect on | None |
| `check_wrong_params` | All four with wrong arm parameters | 2 |
| `recovery_map` | Starting angles each controller saves | None |
| `link_loads` | Largest loads on link 1 | None |
| `compare_tuned` | Default against tuned gains | None |
| `rl/compare_rl.m` | The RL networks on the tests of the other four | None |
| `rl/section8_rl.m` | The RL networks in the realistic tests | None |
| `rerun_all` | All of these in one go, about 2 to 3 hours | None |
| `run_all_checks` | The three main checks at once | 21 |
| `check_app` | The app against the scripts | 8 |
| `firmware/matlab/check_section9.m` | All computer tests of the C code | 6 |
| `versions/check_versions.m` | The same swing-up in every version | 1 |
| `versions/check_fresh_download.m` | 23 scripts from a new download | 23 |
| `test_simulink_plant` | Simulink plant against `ode45` | 3 |
| `test_closed_loop` | Swing-up and balance in Simulink | 4 |
| `test_lqr_simulink` | LQR tests in Simulink | 2 |
| `test_controllers_simulink` | LQR, PID and fuzzy in Simulink | 9 |
| `test_nmpc_simulink` | NMPC in Simulink | 3 |
| `test_simscape` | Simscape arm against the equations | 7 |

### Main model files

**Where each part of the model lives:**

| File | Contents |
|---|---|
| `matlab/params.m` | All parameters |
| `matlab/controller_params.m` | All gains and settings |
| `matlab/controller_params_tuned.m` | The tuned gains |
| `matlab/pendubot_dynamics.m` | Nonlinear state equation |
| `matlab/pendubot_linearize.m` | $`A`$ and $`B`$ about upright |
| `matlab/swingup_control.m` | Energy swing-up |
| `matlab/hybrid_controller.m` | Switching between swing-up and balance |
| `matlab/can_balance.m` | Look-ahead check before balancing |
| `matlab/balance_torque.m` | LQR, PID, fuzzy and NMPC torque |
| `matlab/run_case_real.m` | One run with the realistic effects |
| `matlab/ekf_predict.m` | Kalman filter prediction |
| `matlab/motor_step.m` | Motor model |
| `matlab/pendubot_app.m` | The app with sliders |
| `simulink/pendubot_plant.slx` | Simulink plant |
| `simulink/pendubot_closed_loop.slx` | Simulink plant with the controller |
| `simulink/build_simscape_model.m` | Builds the Simscape arm |
| `matlab/params_cad.m` | Parameters with the CAD masses |
| `matlab/joint_forces.m` | Forces in the joints |
| `cad/link_fea.py` | Finite element stress check, in Python |
| `rl/train.py` | Training of the RL controller, in Python |
| `rl/README.md` | RL method and settings |
| `docs/CONTROLLER_CONSTANTS.md` | All controller constants for the C code |
| `firmware/src/pendubot_control.c` | All four controllers in C |
| `firmware/emulator_replay/check.py` | Tests on the emulated chip |
| `firmware/tuned/` | Tuned constants as C header files |
| `docs/derivation.md` | Equations of motion |
| `cad/CAD_NOTES.md` | CAD dimensions and Onshape steps |

### Controller board files

**Controller board files:**

| File | Contents |
|---|---|
| `pcb/README.md` | Status, checks and open items |
| `pcb/POWER_DESIGN.md` | Power stage calculations and sources |
| `pcb/PIN_MAP.md` | Every pin and connector contact |
| `pcb/parts_list.csv` | All 196 parts |
| `pcb/pendubot_controller.kicad_pro` | The KiCad 10 project |
| `pcb/pendubot_controller_schematic.pdf` | Schematic, six pages |
| `pcb/exports/` | Layout PDF, pictures, 3D model, board files |

### MuJoCo files

Install the Python packages `mujoco` and `numpy` first. The two controller scripts and the video script also need the C code built as a library, with the command in `mujoco/README.md`.

**MuJoCo files:**

| File | Contents |
|---|---|
| `mujoco/pendubot.xml` | The arm |
| `mujoco/check_plant.py` | Accelerations and free fall against MATLAB |
| `mujoco/check_lqr.py` | LQR from a 5 deg lean |
| `mujoco/run_controllers.py` | Swing-up with all four controllers |
| `mujoco/check_disturbance.py` | Push test with all four controllers |
| `mujoco/record_video.py` | Records the video |
| `mujoco/view_model.py` | Opens the arm in a window |
| `matlab/export_mujoco_reference.m` | Exports the MATLAB reference values |

### Videos

**Videos in the results folder:**

| File | Shows |
|---|---|
| [`results/final_compare.mp4`](../results/final_compare.mp4) | **All four side by side**: swing-up, balance and push |
| [`results/final_lean30.mp4`](../results/final_lean30.mp4) | All four from a 30 deg lean, at half speed |
| [`results/final_lqr.mp4`](../results/final_lqr.mp4) | LQR: swing-up, balance and push |
| [`results/final_pid.mp4`](../results/final_pid.mp4) | PID: swing-up, balance and push |
| [`results/final_fuzzy.mp4`](../results/final_fuzzy.mp4) | Fuzzy: swing-up, balance and push |
| [`results/final_nmpc.mp4`](../results/final_nmpc.mp4) | NMPC: swing-up, balance and push |
| [`results/mujoco_swingup.mp4`](../results/mujoco_swingup.mp4) | All four in MuJoCo: swing-up, balance and push |
| [`results/simscape_swingup.mp4`](../results/simscape_swingup.mp4) | LQR swing-up with the CAD arm in Simscape |

Eight older clips in the same folder still show the arm before the change: `swingup_simulink.mp4`, `nmpc_swingup.mp4`, `lqr_lean.mp4`, `lqr_push.mp4`, `lqr_lean20.mp4`, `lqr_lean32.mp4`, `nmpc_lean32.mp4` and `final_lean32.mp4`.

## Update log

| Date | Added |
|---|---|
| December 27, 2026 | First version: plant, Simulink plant, swing-up, switching fix, LQR, early Octave numbers for PID and fuzzy |
| December 27, 2026 | PID and fuzzy results from MATLAB and Simulink, replacing the Octave preview |
| December 27, 2026 | NMPC results from MATLAB and Simulink, and the first CAD draft |
| December 27, 2026 | Made the report simulation-only, explained the 32 deg LQR fall, and added a LaTeX version |
| December 27, 2026 | Four-controller comparison over 150 starts, equal-length NMPC runs, and new NMPC solve times |
| December 27, 2026 | Tests with an unknown mass on link 2, and why NMPC missed one swing-up |
| December 27, 2026 | State-space representation, full derivation, controller details and settings, remaining figures, and a file guide |
| December 27, 2026 | Final runs and videos, `quick_check`, why NMPC swing-ups rise at 0.4 kg, and the new outline numbers |
| December 27, 2026 | Controller board: requirements, power stage, pins, connectors, layout, rule checks and open items |
| December 27, 2026 | The finished controller board in the CAD model, with motor wires, a clear box and new pictures |
| December 27, 2026 | MuJoCo simulation added to the remaining work, and the launch video moved to section 14 |
| December 27, 2026 | Taller stand and larger base in the CAD model, with a battery, emergency stop and accessory plate |
| December 27, 2026 | Remaining work matched to the new outline, sections 8 to 19 |
| December 28, 2026 | Automatic tests, the MATLAB app, and the method for the realistic simulation, with its results marked as pending |
| December 28, 2026 | A broken gain makes the GitHub tests fail, as it should |
| December 28, 2026 | Results of the realistic simulation: noise, encoder, motor, delay, friction, every effect at once and the recovery map |
| December 28, 2026 | Results with wrong arm parameters, which completes the realistic simulation |
| December 28, 2026 | Clearer figures for noise, encoder and wrong parameters, with the same numbers |
| December 28, 2026 | MuJoCo simulation: the model, the check against MATLAB and the controller runs, with the video still pending |
| December 28, 2026 | Video of the MuJoCo simulation, and owners of the remaining work matched to the outline |
| December 28, 2026 | 3D model in Simscape Multibody and the stress check of link 1 |
| December 28, 2026 | Reinforcement learning controller, compared with the other four under ideal conditions |
| December 28, 2026 | Remaining work matched to the new outline, with sections 14.4 and 20 |
| December 29, 2026 | New elbow friction and gentler swing-up, with every result run again. Added the tuned gains, the controller constants, and the learned controller in the realistic tests |
| December 29, 2026 | Controllers in C and on the emulated chip, and the MuJoCo runs repeated with that code |
| December 29, 2026 | The main checks passed in MATLAB with the new model |
| December 29, 2026 | The same swing-up in MATLAB, Simulink, Simscape, MuJoCo and C |
| December 29, 2026 | C code tests with the new gains, from Wesley's MATLAB |
| December 29, 2026 | GitHub test of the new model: all 21 checks passed |
| December 29, 2026 | Everything run again from a fresh download |
| December 29, 2026 | Faster tuned gains, which replace the first tuned set |
