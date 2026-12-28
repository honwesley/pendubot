# Pendubot findings report

**Wesley Hon and Joyce Xu**

This project is simulation and modeling only. Last updated: December 28, 2026. Covers the plant model, the Simulink plant, swing-up, all four balance controllers (LQR, PID, fuzzy and NMPC), tests with an unknown mass, the first CAD draft, the controller board design, the realistic simulation, and the automatic tests and app. Nothing was built.

## 1. Summary

- **The simulated arm swings up from hanging and balances.** Both links stay within 2 deg of upright from 2.28 s, in both MATLAB and Simulink.
- **It also works from other starts.** All 20 random starts near hanging balanced, with a median of 2.35 s and a slowest run of 4.69 s.
- **Checking ahead before balancing fixed the switching.** From hanging, the controller went from 13 mode switches and 3.82 s to 1 switch and 2.28 s.
- **LQR holds the arm upright.** It settles from a 5 deg lean in 0.87 s and recovers 0.75 s after a push on link 2.
- **LQR and fuzzy perform almost the same near upright, and PID is slower.** From a 5 deg lean they settle in 0.87 s, 0.91 s and 2.53 s.
- **Of the four designed controllers, NMPC balances from the most starts.** It balanced 80 of 100 starts near upright, against 75 for PID and 72 each for LQR and fuzzy. It also recovers from a 32 deg lean, where LQR falls.
- **Swing-up is reliable with all four.** From 50 starts near hanging, LQR, PID and fuzzy balanced all 50 and NMPC balanced 49. PID took about twice as long as the others.
- **NMPC's lead depends on a correct model.** With 0.1 kg or more of unknown mass on link 2, PID balances from as many starts as NMPC or more. Every controller balances from fewer starts as the unknown mass grows.
- **NMPC usually finishes on time, but not always.** Its median solve took 1.3 ms against a 10 ms deadline. The slowest was 46.6 ms in one run, 10.5 ms in another and 6.2 ms in a third.
- **The CAD draft is heavier than the simulated arm.** It estimates 0.58 kg and 0.34 kg for the two links, against 0.24 kg each in the simulation.
- **A controller board has been designed, but not built or tested.** It drives the motor and reads both encoders, and it passed KiCad's rule checks with 0 errors. Section 11 lists what those checks do not show.
- **The main checks now run automatically.** All 21 passed in Wesley's MATLAB and on GitHub. A MATLAB app with sliders gives exactly the same results as the scripts (section 13).
- **All four controllers still work in a more realistic simulation.** With noise, encoder steps, a motor model, delay and friction all on, NMPC balances from 79 of 100 starts, PID 73, fuzzy 70 and LQR 68. All 200 swing-ups work (section 12).
- **Swing-up needs a fairly accurate model.** With every arm parameter wrong by up to 10 percent, at least 93 of 100 swing-ups work. At 30 percent it is 65 to 83, while balancing hardly changes (section 12).
- **Estimating the speeds well matters.** The controllers tolerate twice as much sensor noise with a Kalman filter as with a simple filter.
- **The model passed all its checks.** It conserves energy, and Simulink matches `ode45` to 3.98e-06 rad over a 2 s fall.
- **Two more simulators agree with MATLAB.** In MuJoCo, the accelerations match in all 1,000 random states, and all four controllers have the same swing-up and push times. These runs were made in the cloud with a draft C version of the controllers (section 14). Simscape Multibody, in Wesley's MATLAB, gives the same fall and the same LQR swing-up time (section 15).
- **The links look strong enough.** The highest stress estimated in link 1 is 11.3 MPa, about 21 times below the yield strength of the aluminum. The worst loads come from a fall with the motor off, not from a controller. Impacts, screw contact and fatigue are not included (section 15).
- **A learned controller did best in the ideal tests.** A small network trained by reinforcement learning balanced from all 150 starts in each of three trainings, with a median swing-up of 0.93 to 0.99 s. It trained on starts from the same ranges as this test, and it has not been tested with noise, delay or wrong parameters yet (section 16).

**These results describe an assumed arm.** The masses, centers of mass and inertias are solid-bar estimates, not values from the CAD draft. The 3 N·m torque limit and the friction are also assumptions. Different values would change the numbers.

Unless a section says otherwise, every result comes from Wesley's own runs in MATLAB and Simulink R2026b on December 27 and 28, 2026.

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
| Elbow friction | 0 | **Assumption** |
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
A=\begin{bmatrix}0&0&1&0\\0&0&0&1\\45.143&-45.143&-0.1805&0\\-60.190&165.523&0.4512&0\end{bmatrix},\qquad B=\begin{bmatrix}0\\0\\90.241\\-225.602\end{bmatrix}
```

```math
C_y=\begin{bmatrix}1&0&0&0\\0&1&0&0\\0&0&1&0\\0&0&0&1\end{bmatrix},\qquad D_y=\begin{bmatrix}0\\0\\0\\0\end{bmatrix}
```

This $`C_y`$ outputs the full state, which is what the controllers use. If only the two angles were measured, $`C_y`$ would keep just its first two rows. $`D_y`$ is zero because the torque never changes an output instantly.

- **The signs in $`B`$ are opposite.** A positive motor torque speeds up link 1 one way and whips link 2 the other way, 2.5 times as hard. This is how one motor can balance both links.
- **The last column of $`A`$ is zero in the bottom rows** because the model has no elbow friction ($`b_2=0`$).

**These numbers were computed in Python.** They use the values in `matlab/params.m` and the formulas in `matlab/pendubot_linearize.m`. They give the same open-loop eigenvalues and the same LQR gain as Wesley's MATLAB.

### Stability and controllability

- **Upright is unstable.** The eigenvalues of $`A`$ are $`-13.675`$, $`-5.086`$, $`5.055`$ and $`13.525`$. Two are positive, and the faster one doubles a small error about every 0.05 s.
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
| Work balance error over 5 s, with torque and friction | 4.41e-12 J | 1e-6 J |
| Released 0.01 rad from hanging, largest link 1 deviation | 0.01 rad | 0.05 rad |
| Released 0.01 rad from upright, largest link 1 deviation | 5.47 rad | Must exceed 1 rad |
| Largest energy increase during a free fall | 0 J | 1e-6 J |

Hanging is stable and upright is not, as expected. In the 10 s free fall, friction takes the energy from 1.3289 J down to 0.1687 J.

![Free fall from 5 deg](../results/val_fall.png)

*Free fall from 5 deg with no motor torque. Link 2 spins through several full turns, so angles beyond 360 deg are normal.*

![Energy drift with no torque or friction](../results/val_energy.png)

*Energy drift with no torque or friction. The scale is $`10^{-11}`$ J, so this is only solver error.*

![Released 0.01 rad from each rest position](../results/val_equilibria.png)

*Released 0.01 rad from each rest position. Near hanging the arm only rocks. Near upright it falls.*

### Simulink matches the equations

| Check | Result | Limit |
|---|---|---|
| Largest angle difference from `ode45`, 2 s fall | 3.98e-06 rad | 0.001 rad |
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
| $`k_p`$ | 6 1/s² | Pulls link 1 toward upright |
| $`k_d`$ | 4 1/s | Damps link 1 |
| $`k_e`$ | 80 | Energy pumping through link 1's speed |
| $`k_x`$ | 8 | Energy pumping through link 2's speed |
| Kick | 8 rad/s² | Added when both speeds are under 0.05 rad/s and the energy is off by more than 0.2 J |
| Start balancing below | $`V=40`$ | Then the look-ahead decides |
| Give up above | $`V=120`$ | Back to swing-up |
| Look-ahead | 0.4 s, 2 ms steps | Simulates the balance controller with the torque limit |

The gains come from the portfolio demo. The look-ahead was added in this project.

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

![The same swing-up in plain MATLAB](../results/swingup_matlab.png)

*The same swing-up in plain MATLAB.*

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

The gain is `K = [-29.311 -25.212 -6.466 -3.422]`.

The weights come from the portfolio demo. $`P`$ solves the Riccati equation, and $`K`$ follows from it:

```math
A^TP + PA - PBR^{-1}B^TP + Q = 0,\qquad K = R^{-1}B^TP
```

```math
P=\begin{bmatrix}190.330&124.402&41.287&16.775\\124.402&89.502&27.468&11.211\\41.287&27.468&9.117&3.704\\16.775&11.211&3.704&1.512\end{bmatrix}
```

The entries of $`P`$ were computed in Python and reproduce the $`K`$ from MATLAB. $`P`$ also measures closeness to upright in the switching rule.

| | Real parts of eigenvalues |
|---|---|
| No control | -13.675, -5.086, 5.055, 13.525 |
| With LQR | -172.782, -6.030, -6.030, -3.853 |

Two positive values without control mean the arm falls by itself. With LQR all are negative, so upright is stable for small angles. The linear model matches a numerical derivative of the full model to 2.63e-10, and the arm is controllable from the shoulder motor alone.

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

![The same two LQR tests in Simulink](../results/lqr_simulink.png)

*The same two LQR tests in Simulink.*

There are also videos of [a 20 deg lean](../results/lqr_lean.mp4) and [the push](../results/lqr_push.mp4).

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
- **Without the integral it is close to LQR.** Written as $`\tau=-Kx`$, its four gains are $`-28.491`$, $`-25.212`$, $`-6.010`$ and $`-3.422`$. LQR's are $`-29.311`$, $`-25.212`$, $`-6.466`$ and $`-3.422`$.
- **The integral makes it slower.** It adds a slow eigenvalue at $`-0.74`$, computed in Python. LQR's slowest is $`-3.85`$. This matches the slow creep back to upright in the tests.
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

**Final error in the three standard tests, in degrees:**

| Test | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|
| 5 deg start | 3.9e-6 | 0.48 | 1.6e-5 | 3.8e-6 |
| Push | 1.8e-4 | 0.81 | 4.6e-4 | 1.8e-4 |
| Swing-up | 8.7e-12 | 0.099 | 2.7e-12 | 1.1e-11 |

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
| **Balance only** | Balanced | 72 of 100 | 75 of 100 | 72 of 100 | **80 of 100** |
| | Median / slowest time | 1.06 / 1.35 s | 3.30 / 4.42 s | 1.08 / 1.27 s | 1.05 / 1.48 s |
| | Median RMS torque | 0.178 N·m | 0.196 N·m | 0.180 N·m | 0.190 N·m |
| **Swing-up** | Balanced | **50 of 50** | **50 of 50** | **50 of 50** | 49 of 50 |
| | Median / slowest time | 2.32 / 5.55 s | 5.06 / 8.23 s | 2.70 / 6.35 s | 2.53 / 5.19 s |
| | Median RMS torque | 0.649 N·m | 0.495 N·m | 0.818 N·m | 0.844 N·m |
| | Average mode switches | 1.24 | 1.20 | 1.32 | 1.20 |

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
- **NMPC's swing-ups go back up at 0.4 kg, from 11 to 17.** PID's also rise, from 12 to 14. A C++ copy of the model, not MATLAB, suggests that at this one mass the first swing happens to reach a state NMPC can hold. In 200 starts it held the first catch 133 times at 0.4 kg, but only 58 at 0.3 kg and 48 at 0.5 kg. So it is not a sign that NMPC handles heavy masses better.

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

### Final runs and videos

Each controller swings the arm up from hanging, balances it, and then takes a push on joint 2 at 8 s. This is two runs joined at 7 s, and the second starts exactly where the first ended. The push is the same as before, 0.05 N·m for 0.1 s.

| | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|
| Upright within 2 deg from | 2.28 s | 5.39 s | 1.32 s | 2.01 s |
| Back within 2 deg after the push | 0.75 s | 1.98 s | 0.77 s | 0.75 s |

**All four recover from the push.** PID takes 1.98 s here and 2.04 s in the earlier push test, because this push starts from where its swing-up ended and not from exactly upright. The controller memory is also reset at 7 s.

**From a 32 deg lean, only NMPC recovers.** LQR, PID and fuzzy all fall, which the half-speed video shows side by side. The videos are listed in appendix A.

**The results repeat.** A separate one-minute script, `quick_check`, reran the 5 deg and swing-up tests for all four controllers, the energy check and the Simulink swing-up. All 10 checks passed, and every time matched the earlier result to 0.01 s.

### Limits of this comparison

- **The PID gains are fixed numbers from the portfolio demo.** Better tuning might close the gap. They would also need retuning if the masses change, while the other three update automatically.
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
| Peak power from the supply | 74 W, or 3.1 A | Simulated swing-up |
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

The runs so far use perfect sensors and a motor that gives exactly the torque it is asked for. This section adds the effects a real arm would have, one at a time and then together. **All four controllers still work with every effect on.** NMPC still balances from the most starts. All results are from Wesley's MATLAB on December 28, 2026.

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
| 8.2 Motor | Ideal motor and both back-EMF values, 20 noise patterns per case | Every run works, using at most 9 V of the 24 V |
| 8.3 Delay | 0 to 25 ms, with 50 balance starts and 20 swing-ups each | 5 ms is fine. At 10 ms no run settles |
| 8.3 Friction | 0 to 20 mN·m per joint, with the same starts | At 3 mN·m no run settles, but most stay up |
| 8.4 All at once | The comparison from section 9 with every effect on | Slightly fewer balance starts, and all 200 swing-ups work |
| 8.5 Wrong parameters | The arm's masses, lengths, centers of mass, inertias and viscous friction all wrong at once | At least 98 of 100 arms balance even at 30 percent error, but swing-up drops to between 65 and 83 |
| 8.6 Recovery map | 441 starting angles per controller, from rest. Ideal sensors and motor | NMPC saves the most, 223 of 441 |

### Noise

**The Kalman filter copes with about twice as much noise as the simple filter.** Each count below is out of 30: a 5 deg start, a push and a swing-up, with 10 noise patterns each.

**Runs that worked, out of 30, with angle noise:**

| Speeds from | Noise | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|---|
| Simple filter | 0.05 and 0.1 deg | 30 | 30 | 30 | 30 |
| Simple filter | 0.2 deg | 0 | 0 | 0 | 2 |
| Simple filter | 0.5 and 1 deg | 0 | 0 | 0 | 0 |
| Kalman filter | 0.05 to 0.2 deg | 30 | 30 | 30 | 30 |
| Kalman filter | 0.5 deg | 27 | 24 | 27 | 27 |
| Kalman filter | 1 deg | 9 | 13 | 8 | 9 |

![Runs that worked at each noise level, by test](../results/noise_seeds.png)

*Runs that worked at each noise level, by test. Each point is 10 noise patterns, and many curves overlap.*

![True and estimated speeds in one LQR swing-up with 0.1 deg of noise](../results/speed_estimates.png)

*True and estimated speeds in one LQR swing-up with 0.1 deg of noise. With the simple filter the arm itself shakes more, because the noisy speeds feed back into the torque.*

With the Kalman filter and 0.1 deg of noise, the median times stay close to the ideal ones. LQR settles from 5 deg in 0.88 s, against 0.87 s without noise.

### Encoder and motor

**The example encoder is fine enough.** At 8000 counts per turn, every run works with the Kalman filter. Each count below is out of 20: 10 balance starts within 5 deg and 10 swing-ups.

Runs that worked, out of 20, with a coarser encoder and no other noise.

| Speeds from | Counts per turn | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|---|
| Simple filter | 64 to 512 | 0 | 0 | 0 | 0 |
| Simple filter | 1024 | 19 | 20 | 18 | 20 |
| Simple filter | 8000 | 18 | 19 | 20 | 20 |
| Kalman filter | 64 and 128 | 0 | 0 | 0 | 0 or 1 |
| Kalman filter | 256 | 0 | 0 | 1 | 0 |
| Kalman filter | 512 | 18 | 13 | 12 | 17 |
| Kalman filter | 1024 | 19 | 20 | 20 | 20 |
| Kalman filter | 8000 | 20 | 20 | 20 | 20 |

![Starts that worked with each encoder](../results/encoder_limit.png)

*Starts that worked with each encoder. Each point is 10 starts, and many curves overlap.*

With only 10 starts per test, a difference of one or two runs may be chance.

**The motor model does not stop any controller.** All 480 runs worked with the Kalman filter, 0.1 deg of noise and 8000 counts. The highest voltage was 8.96 V and the highest current was 9.38 A. The two back-EMF values gave almost the same times.

![Settling times with an ideal motor and with the motor model](../results/motor_seeds.png)

*Settling times with an ideal motor and with the motor model. Each dot is one noise pattern. No run failed.*

**Swing-up times vary much more with the motor model.** LQR took 2.23 to 2.31 s with an ideal motor, but 1.54 to 6.22 s with the motor model. Its median rose from 2.29 s to 2.59 s. Balance from 5 deg barely changed.

### Delay and friction

**The torque can arrive about 8 ms late.** From a 5 deg start, LQR and NMPC still settle within 2 deg at 9 ms, and PID and fuzzy at 8 ms. With more delay the arm wobbles, and later it falls.

**Longest delay that works from a 5 deg start, tested in 1 ms steps:**

| Result | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|
| Settles within 2 deg | 9 ms | 8 ms | 8 ms | 9 ms |
| Stays within 20 deg | 23 ms | 24 ms | 23 ms | 22 ms |

![Starts that settled within 2 deg, and starts that were still up at the end, for each delay](../results/delay.png)

*Starts that settled within 2 deg, and starts that were still up at the end, for each delay. The 20 deg limit for still being up is a test choice.*

**Dry friction makes the arm wobble before it makes it fall.** With 3 mN·m at both joints, no start settles within 2 deg. Up to 10 mN·m, most of the starts that work without friction still stay up.

Balance starts out of 50, settled within 2 deg / still up within 20 deg.

| Friction per joint | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|
| 0 mN·m | 35 / 35 | 36 / 36 | 35 / 35 | 39 / 39 |
| 1 mN·m | 35 / 35 | 18 / 36 | 35 / 35 | 39 / 39 |
| 2 mN·m | 35 / 35 | 6 / 36 | 35 / 35 | 39 / 39 |
| 3 mN·m | 0 / 34 | 0 / 36 | 0 / 35 | 0 / 38 |
| 10 mN·m | 0 / 34 | 0 / 35 | 0 / 34 | 0 / 40 |
| 20 mN·m | 0 / 18 | 0 / 1 | 0 / 9 | 0 / 10 |

- **PID is the most sensitive.** It drops from 36 to 18 starts at only 1 mN·m.
- **The elbow causes the wobble.** With 10 mN·m at the elbow alone, LQR's average angle error in the last second of a 5 deg start is 6.5 deg. With the same friction at the shoulder alone, it stays near zero. The motor can push against shoulder friction directly, but not against friction at the elbow.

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
| Balance, 100 starts | Ideal | 72 | 75 | 72 | 80 |
| Balance, 100 starts | All effects | 68 | 73 | 70 | 79 |
| Swing-up, 50 starts | Ideal | 50 | 50 | 50 | 49 |
| Swing-up, 50 starts | All effects | 50 | 50 | 50 | 50 |
| Swing-up, median time | Ideal | 2.32 s | 5.06 s | 2.70 s | 2.53 s |
| Swing-up, median time | All effects | 2.87 s | 5.59 s | 2.89 s | 2.24 s |

- **NMPC still balances from the most starts**, 79 of 100. The order of the controllers barely changes.
- **The motor works harder.** From a 5 deg start, LQR's RMS torque over 5 s rises from 0.088 to 0.233 N·m, because it keeps reacting to noise.
- **The arm never comes fully to rest.** In those runs the average angle error in the last second is 0.13 to 0.15 deg for LQR, fuzzy and NMPC, and 0.40 deg for PID.

### Recovery map

**NMPC saves the most starting angles, 223 of 441.** PID saves 203, LQR 193 and fuzzy 191. The starts are at rest on an even grid, up to 40 deg for link 1 and 60 deg for link 2.

![Starting angles each controller can save, and how long it takes](../results/recovery_map.png)

*Starting angles each controller can save, and how long it takes. Gray means not saved.*

- **The shape is a diagonal band.** The arm is easiest to save when link 2 leans back over link 1, so the two angles have opposite signs.
- **With the arm straight, NMPC reaches further.** It saves leans up to 32 deg, and the others up to 24 deg. The grid steps by 4 deg.
- **NMPC alone saves 22 starts.** Only 2 starts are saved by another controller but not by NMPC.

This test uses the ideal model, and the motor cuts out if link 1 passes 90 deg. The percentages depend on the angle ranges chosen.

### Wrong parameters

**Balancing hardly suffers when the arm differs from the model, but swing-up does.** From a 5 deg start, every controller balances at least 98 of 100 arms, even with every parameter wrong by up to 30 percent. Swing-up is much more sensitive.

**Swing-ups that worked, out of 100 different arms:**

| Largest error in each parameter | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|
| 5 percent | 99 | 96 | 99 | 99 |
| 10 percent | 97 | 93 | 98 | 97 |
| 20 percent | 93 | 91 | 85 | 90 |
| 30 percent | 83 | 81 | 65 | 72 |

The controllers keep the original values. Only the true arm changes: both lengths, masses, centers of mass and inertias, and the viscous friction at the shoulder. Each changes independently within the range, and all four controllers face the same 100 arms. The ranges are test choices, and the sensors and motor are ideal.

**With large errors, LQR and PID swing up more reliably than NMPC and fuzzy.** The test does not show why.

![Left and middle: all parameters wrong at once](../results/wrong_params.png)

*Left and middle: all parameters wrong at once. Right: swing-ups that worked with one wrong parameter. In its labels, len is a link's length, m its mass, r its center of mass and J its inertia, and b1 is the shoulder friction.*

One parameter was also changed at a time, with 40 values from 30 percent too low to 30 percent too high:

**Swing-ups that worked, out of 40, with one wrong parameter:**

| Wrong parameter | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|
| Link 1 length | 37 | 39 | 33 | 33 |
| Link 1 mass | 40 | 36 | 40 | 40 |
| Link 2 mass | 39 | 39 | 36 | 38 |
| Link 2 center of mass | 40 | 40 | 27 | 40 |
| Link 2 inertia | 39 | 37 | 40 | 40 |
| Link 2 length, link 1 center of mass, link 1 inertia, friction | 40 | 40 | 40 | 40 |

**Link 1's length matters most overall.** The largest single drop is fuzzy with a wrong center of mass on link 2, at 27 of 40.

## 13. Automatic tests and the app

### Automatic tests

**One command now runs the main checks and stops with an error if any of them fails.** `run_all_checks` passed 3 of 3 in Wesley's MATLAB, with 21 PASS lines in total.

**Results of the automatic tests in Wesley's MATLAB:**

| Check | What it covers | Passed |
|---|---|---|
| `quick_check` | All four controllers, the energy check and Simulink | 10 of 10 |
| `validate_plant` | Equations, energy and stability of the plant | 6 of 6 |
| `check_lqr` | Linear model, balance and push | 5 of 5 |

It also counts the PASS lines, so a check that stops early or skips Simulink counts as a failure. The results are the same as the earlier ones in this report.

**The same checks also pass on GitHub.** They run on GitHub's computers after each push that changes the MATLAB or Simulink code. The first run, [on December 28](https://github.com/honwesley/pendubot/actions/runs/52252998122), passed all 21 checks in about 3 minutes, with MATLAB R2026b.

**The tests also catch a mistake.** On a separate test branch, the LQR gain was cut to 30 percent on purpose, and [the GitHub run failed as it should](https://github.com/honwesley/pendubot/actions/runs/52253657785). Three of the 21 checks failed, all of them LQR settling times. The arm settled sooner than expected in those runs, but the tests compare with the known results, so any change counts as a failure. Two starts are not enough to call the weaker gain better.

The longer tests, such as the 150-start comparison and the app check, only run in MATLAB on Wesley's computer.

### MATLAB app

**The app runs any of the four controllers with sliders.** You can set the starting angle, a push on joint 2, an unknown tip mass, the torque limit and the run length, then watch the arm move. Start it with `pendubot_app`. It uses the ideal model, without the effects from section 12.

![The app after a 7 s LQR swing-up](../results/app.png)

*The app after a 7 s LQR swing-up. The run length slider still shows 8 because the test script changed only the number box.*

**The app gives exactly the same results as the scripts.** `check_app` pressed the app's Run button and compared every angle, speed and torque with a direct run. All 8 comparisons matched.

**Time to stay within 2 deg, the same in the app and the scripts:**

| Test | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|
| Swing-up from hanging | 2.28 s | 5.39 s | 1.32 s | 2.01 s |
| Balance with changed settings | 1.63 s | 3.83 s | 1.66 s | 1.62 s |

The second test starts at a 10 deg lean and pushes joint 2 with 0.05 N·m at 1 s. It also adds 0.1 kg to the tip without telling the controller, and lowers the torque limit to 2 N·m.

## 14. MuJoCo simulation

**MuJoCo gives the same motion as MATLAB, and all four controllers work in it.** MuJoCo is a separate physics simulator. It works out the motion from the masses and joints in a model file, so it checks the equations in this report without using them. Joyce built the model and wrote the checks.

**These numbers come from a cloud run of Joyce's code** on December 28, 2026, with MuJoCo 4.2.0, not from Wesley's computer. The MATLAB values next to them are the ones from the earlier sections.

### The model

The file `mujoco/pendubot.xml` has two links on two hinges, with the motor on the shoulder only. It uses the same angles and the same numbers as `matlab/params.m`. The masses, inertias, friction and torque limit are still assumptions.

**Settings of the MuJoCo model:**

| Setting | Value |
|---|---|
| Length of each link | 0.2794 m |
| Mass of each link | 0.2433 kg |
| Inertia of each link about its center | 0.001583 kg·m² |
| Shoulder friction | 0.002 N·m·s/rad |
| Elbow friction | None |
| Torque limit | 3 N·m |
| Time step | 1 ms, fourth-order Runge-Kutta |

![The arm in MuJoCo: hanging, leaning and upright](figures/mujoco_arm.png)

*The arm in MuJoCo: hanging, leaning and upright. Link 1 is blue and link 2 is orange.*

### Check against the MATLAB plant

**Both checks passed.** Joyce exported the reference values from the MATLAB plant, and `mujoco/check_plant.py` compares MuJoCo with them.

**MuJoCo against the MATLAB plant:**

| Check | Largest difference | Limit |
|---|---|---|
| Accelerations in 1,000 random states | 7.9e-10, relative | 1e-6 |
| Final state after a 2 s fall with no torque | 7.8e-8 rad or rad/s | 1e-5 |

The random states cover all angles, speeds up to 5 rad/s and torques up to 3 N·m. Over the whole fall, no angle or speed differs by more than 2.6e-7 rad or rad/s.

![The same fall in MATLAB and MuJoCo, from 0.3 rad and 0.2 rad](figures/mujoco_free_fall.png)

*The same fall in MATLAB and MuJoCo, from 0.3 rad and 0.2 rad. The curves lie on top of each other. Link 2 is measured from link 1.*

**The check also catches small mistakes.** With both masses changed by only 0.01 percent, all 1,000 acceleration cases failed. With the friction 5 percent too high, 997 failed.

### Controllers

**All four controllers swing up, balance and recover from the push, with the same times as MATLAB.** These runs use the C version of the controllers from `firmware/`, which is **still a draft**. It runs here in double precision, with gains made in Octave.

Time to stay within 2 deg of upright. The push time counts from the end of the push.

| Test | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|
| Swing-up, MuJoCo | 2.28 s | 5.39 s | 1.32 s | 2.01 s |
| Swing-up, MATLAB | 2.28 s | 5.39 s | 1.32 s | 2.01 s |
| Push, MuJoCo | 0.75 s | 2.04 s | 0.77 s | 0.75 s |
| Push, MATLAB | 0.75 s | 2.04 s | 0.77 s | 0.75 s |

A separate LQR test uses the gain from MATLAB instead of the C code. From a 5 deg lean it settles in 0.87 s, also the same as in MATLAB.

![Swing-up in MuJoCo with each controller](figures/mujoco_swingup.png)

*Swing-up in MuJoCo with each controller. The dashed line marks when both links stay within 2 deg. Link 2 is measured from link 1, and its line breaks where the angle passes 180 deg.*

**Matching times do not show how a real arm would behave.** MuJoCo was given the same assumed masses, friction and time step as MATLAB. The match supports the equations and the code, not the assumed values.

### Video

**The video shows all four controllers side by side**, each in one continuous run: swing-up, balance, then a 0.05 N·m push on joint 2 from 8.0 to 8.1 s. [Watch it here](../results/mujoco_swingup.mp4). It was made by `mujoco/record_video.py`. It plays in real time. Like the runs above, it uses the draft C controllers and the assumed masses, friction and torque limit, and it was recorded in the cloud.

![One frame of the video, 0.9 s into the swing-up](figures/mujoco_video.png)

*One frame of the video, 0.9 s into the swing-up.*

The swing-up times are the same as in the table. After the push, LQR, fuzzy and NMPC also take the same times. PID takes 2.10 s instead of 2.04 s, because this run doesn't start at rest: PID is still settling from the swing-up when the push comes.

**The controller runs should be repeated** when the C code is finished and checked against MATLAB (outline section 9.1).

## 15. 3D model and stress check

**A 3D model built from the CAD moves the same way as the equations, and link 1 is far stronger than the simulated loads need.** The first part ran in Wesley's MATLAB. The stress calculation uses loads from Wesley's MATLAB, but was run in Python.

### 3D model in Simscape Multibody

Simscape Multibody is MATLAB's own tool for simulating connected parts. The model combines the CAD shapes, two joints and the same controller block as the Simulink model. **The CAD shapes are only for looks.** The masses still come from `matlab/params.m`, so they are assumptions here too.

![The arm in Simscape Multibody during the swing-up, 1.33 s after the start](figures/simscape_arm.png)

*The arm in Simscape Multibody during the swing-up, 1.33 s after the start.*

**All 7 checks passed.** Two of them repeat a 2 s fall with the motor off, from 0.3 rad and 0.2 rad. The other five are from a 10 s LQR swing-up from hanging.

**Simscape against the project's equations in MATLAB:**

| Check | Result | Limit |
|---|---|---|
| Fall with solid-bar masses, largest angle difference | 5.0e-7 rad | 1e-4 rad |
| Fall with CAD masses, largest angle difference | 2.8e-6 rad | 1e-4 rad |
| Swing-up, largest angle difference in the first second | 2.1e-7 rad | 1e-3 rad |
| Swing-up, difference in time to stay within 2 deg | 0 s | 0.02 s |
| Swing-up, final angle error | 1.2e-11 deg | 0.1 deg |
| Swing-up, torque over the 3 N·m limit | 0 N·m | 1e-9 N·m |
| Swing-up, ends in balance mode | Yes | Yes |

Both versions stay within 2 deg from 2.284 s. The [video](../results/simscape_swingup.mp4) shows the first 6 s with the CAD arm.

![The 2 s fall in Simscape and from the equations, with both sets of masses](../results/simscape_fall.png)

*The 2 s fall in Simscape and from the equations, with both sets of masses. The curves lie on top of each other.*

![LQR swing-up in Simscape and in plain MATLAB](../results/simscape_swingup.png)

*LQR swing-up in Simscape and in plain MATLAB. The torque is from Simscape.*

### Loads on link 1

`matlab/link_loads.m` works out the forces in the arm from the simulated motion, over 8 s runs. It covers a swing-up with each controller, and a fall from 5 deg with the motor off.

Largest loads on link 1 with the solid-bar masses. Forces are in N, and bending and twist in N·m.

| Run | Elbow force | Pull | Bending in plane | Bending out of plane | Twist |
|---|---|---|---|---|---|
| LQR | 17.4 | 18.2 | 3.01 | 0.245 | 0.155 |
| PID | 17.4 | 18.2 | 3.01 | 0.245 | 0.155 |
| Fuzzy | 15.4 | 18.2 | 3.01 | 0.199 | 0.134 |
| NMPC | 17.3 | 18.2 | 3.01 | 0.245 | 0.155 |
| Fall, motor off | 67.5 | 83.1 | 0.51 | 0.968 | 0.132 |

**Falling loads the arm much more than any controller does.** The elbow force reaches 67.5 N in the fall, against at most 17.4 N in the swing-ups. That force also bends link 1 out of its plane, because link 2 sits 14.35 mm in front of it. In the swing-ups, the motor torque causes most of the bending.

![Elbow force in each run](../results/link_loads.png)

*Elbow force in each run. With the CAD masses only LQR and the fall were run, because PID was not tuned for them.*

### Stress in link 1

The largest value of each load was used, as if they all happened at the same moment. That overestimates the stress in these runs. A hand calculation for a plain bar was compared with a finite element model of the CAD link, which splits the part into small pieces and includes its holes. The columns are for the two sets of masses, and the plain bar has no holes, so it has no value there.

**Stress in link 1 in MPa, by hand and with finite elements (FE):**

| Stress | Solid bar, hand | Solid bar, FE | CAD, hand | CAD, FE |
|---|---|---|---|---|
| Pull, mid-link | 0.26 | 0.26 | 0.14 | 0.14 |
| Bending in plane, mid-link | 1.10 | 1.10 | 1.08 | 1.08 |
| Bending out of plane, mid-link | 2.84 | 2.84 | 1.60 | 1.60 |
| Highest, at a screw hole | None | 11.3 | None | 6.6 |
| Yield divided by highest | None | 21 | None | 36 |

**The highest stress is 11.3 MPa, about 21 times below the yield strength.** Yield is where aluminum starts to bend permanently. The 240 MPa used here is a published minimum for 6061-T6. Four meshes gave 10.5, 11.0, 11.2 and 11.3 MPa as the pieces at the holes got smaller, and the last step changed the peak by only 1 percent.

![Stress in link 1](../results/link_fea.png)

*Stress in link 1. The highest values are at the screw holes. The two color scales are different.*

**This is an estimate for link 1 only.** It has these limits:

- Link 2, the shafts, the screws and the stand were not checked.
- Screw contact and tightening, impacts and fatigue were left out.
- The masses and the 8 mm gap between the links are assumed.
- Only one fall was simulated for each set of masses. Another start could load the link more.

## 16. Reinforcement learning controller

**A fifth controller learned by trial and error, and it balanced from every test start under ideal conditions.** This is reinforcement learning (RL): a program tries torques in the simulation, gets a score for each step, and slowly learns what scores well. It was trained in the MuJoCo model on a cloud computer. The results below are from Wesley's MATLAB.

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

**All three trainings balanced from all 150 starts.** These are the same starts, run lengths and rules as in the comparison of the other four controllers.

The same 150 starts for all controllers. Times are until both links stay within 2 deg, over the starts each one balanced.

| Controller | Near upright, balanced | Median | Slowest | Near hanging, balanced | Median | Slowest |
|---|---|---|---|---|---|---|
| RL, seed 1 | 100 of 100 | 0.82 s | 1.19 s | 50 of 50 | 0.93 s | 1.11 s |
| RL, seed 2 | 100 of 100 | 0.83 s | 1.19 s | 50 of 50 | 0.94 s | 1.10 s |
| RL, seed 3 | 100 of 100 | 0.82 s | 1.39 s | 50 of 50 | 0.99 s | 1.05 s |
| LQR | 72 of 100 | 1.06 s | 1.35 s | 50 of 50 | 2.32 s | 5.55 s |
| PID | 75 of 100 | 3.30 s | 4.42 s | 50 of 50 | 5.06 s | 8.23 s |
| Fuzzy | 72 of 100 | 1.08 s | 1.27 s | 50 of 50 | 2.70 s | 6.35 s |
| NMPC | 80 of 100 | 1.05 s | 1.48 s | 49 of 50 | 2.53 s | 5.19 s |

![Share of starts balanced over time](../results/rl_comparison.png)

*Share of starts balanced over time. The three black lines are the three RL trainings.*

**It is also faster in the three standard tests, but it does not come to rest as exactly.** It stops 0.02 to 0.05 deg from upright, while LQR reaches about 4e-6 deg from the 5 deg start. PID was still 0.48 deg off on average at the end of that test.

The three standard tests. Times are until both links stay within 2 deg.

| Test | RL, seed 1 | RL, seed 2 | RL, seed 3 | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|---|---|---|
| 5 deg start | 0.51 s | 0.57 s | 0.40 s | 0.87 s | 2.53 s | 0.91 s | 0.87 s |
| Push on joint 2 | 0.40 s | 0.41 s | 0.28 s | 0.75 s | 2.04 s | 0.77 s | 0.75 s |
| Swing-up from hanging | 0.98 s | 1.05 s | 1.00 s | 2.28 s | 5.39 s | 1.32 s | 2.01 s |

The networks were trained in MuJoCo but work the same on the MATLAB equations. A Python run of the same tests on both gave the same numbers.

### Limits of this comparison

- **The test suits the network.** It trained on random starts from ranges that include this test's starts, though never on the test starts themselves. The other four controllers were not tuned for these starts.
- **Training and testing used the same ideal arm.** There was no noise, delay, dry friction, motor model or wrong mass. Those tests are being run next.
- **Nothing proves that it always works.** The network gives no guarantee for starts that were not tested. The LQR design at least has a stability check near upright.
- **The arm is still assumed**, with the same masses, friction and 3 N·m limit as everywhere else in this report.

## 17. What is still open

**Sections 9, 14.4 and 16 to 20 of [the outline](../OUTLINE.md) are the remaining work.** All of it stays on the computer. The web demo, outline section 15, is finished and [live on the portfolio site](https://honwesley.github.io/honwesley-portfolio/projects/pendubot.html).

| Outline section | Work | Who |
|---|---|---|
| 2.3 | Optional: rerun with the CAD draft masses, to see how much they matter | Not assigned |
| 9 | The controller in C, tested against MATLAB and on a simulated microcontroller | Joyce |
| 14.4 | Run the reinforcement learning controller through the tests with noise, delay, friction and wrong parameters | Wesley |
| 16 | One-page poster and slides | Wesley |
| 17 | This report: add the new results, update the summary and limits, final read-through | Wesley |
| 18 | Final check: tune the controllers and rerun the comparison, run the same test in every version of the model, run everything from a fresh download, and tag version 1.0 on GitHub | Wesley |
| 19 | Launch video | Wesley |
| 20 | Publish: the portfolio page with the video and final write-up, and a LinkedIn post | Wesley |

## A. Files and how to run them

### Scripts

Run the first group from `matlab/`, the second from `simulink/`, and `compare_rl` from `rl/`. They need MATLAB with Simulink and Control System Toolbox, and `test_simscape` also needs Simscape Multibody. Every PASS line passed on Wesley's computer.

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
| `rl/compare_rl.m` | The RL networks on the tests of the other four | None |
| `run_all_checks` | The three main checks at once | 21 |
| `check_app` | The app against the scripts | 8 |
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
| [`results/final_lean32.mp4`](../results/final_lean32.mp4) | All four from a 32 deg lean, at half speed |
| [`results/final_lqr.mp4`](../results/final_lqr.mp4) | LQR: swing-up, balance and push |
| [`results/final_pid.mp4`](../results/final_pid.mp4) | PID: swing-up, balance and push |
| [`results/final_fuzzy.mp4`](../results/final_fuzzy.mp4) | Fuzzy: swing-up, balance and push |
| [`results/final_nmpc.mp4`](../results/final_nmpc.mp4) | NMPC: swing-up, balance and push |
| [`results/mujoco_swingup.mp4`](../results/mujoco_swingup.mp4) | All four in MuJoCo: swing-up, balance and push |
| [`results/simscape_swingup.mp4`](../results/simscape_swingup.mp4) | LQR swing-up with the CAD arm in Simscape |
| `results/swingup_simulink.mp4` | Swing-up with LQR in Simulink |
| `results/nmpc_swingup.mp4` | Swing-up with NMPC |
| `results/lqr_lean.mp4` | LQR from a 20 deg lean, 5 s long |
| `results/lqr_push.mp4` | LQR after a push on joint 2 |
| `results/lqr_lean20.mp4` | The same lean, 2.5 s long |
| `results/lqr_lean32.mp4` | LQR falling from 32 deg |
| `results/nmpc_lean32.mp4` | NMPC recovering from 32 deg |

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
