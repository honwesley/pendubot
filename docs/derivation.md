# Pendubot equations of motion

## Convention (confirmed, use it in every file)

- $q_1$ is the absolute angle of link 1 from vertically **up**. $q_2$ is the angle of link 2 **relative** to link 1.
- Positive angles rotate from up ($+y$) toward $+x$, clockwise as drawn.
- State $x = [q_1,\ q_2,\ \dot q_1,\ \dot q_2]^T$. Input $\tau$ is the motor torque on joint 1 only.
- Upright is $x = [0,0,0,0]^T$. Hanging is $x = [\pi,0,0,0]^T$.

Portfolio Figure 2 draws $\theta_1$ from the horizontal, counterclockwise. Do not use that figure's angles here.

Symbols: $m_i$ mass, $l_i$ length, $r_i$ distance from the driving joint to the center of mass, $I_i$ inertia about the center of mass, $b_i$ viscous friction. Values are in `matlab/params.m`.

## Kinematics

$$x_{c1} = r_1\sin q_1, \qquad y_{c1} = r_1\cos q_1$$

$$x_{c2} = l_1\sin q_1 + r_2\sin(q_1+q_2), \qquad y_{c2} = l_1\cos q_1 + r_2\cos(q_1+q_2)$$

## Energy

Define

$$a = I_1 + m_1r_1^2 + m_2l_1^2, \quad d = I_2 + m_2r_2^2, \quad h = m_2l_1r_2, \quad p = (m_1r_1+m_2l_1)g, \quad s = m_2r_2g$$

These are `p.a`, `p.d`, `p.h`, `p.p` and `p.s` in `params.m`. Differentiating the positions and adding the rotational terms gives

$$T = \tfrac12(a+d+2h\cos q_2)\dot q_1^2 + (d+h\cos q_2)\dot q_1\dot q_2 + \tfrac12 d\,\dot q_2^2$$

$$V = p\cos q_1 + s\cos(q_1+q_2)$$

$V$ is zero at motor shaft height, so at rest $E = p+s$ upright and $E = -(p+s)$ hanging.

## Euler-Lagrange result

With $L = T - V$ and generalized forces $[\tau,\ 0]^T$, no friction:

$$M(q)\ddot q + C(q,\dot q)\dot q + G(q) = \begin{bmatrix}\tau\\0\end{bmatrix}$$

$$M = \begin{bmatrix} a+d+2h\cos q_2 & d+h\cos q_2\\ d+h\cos q_2 & d\end{bmatrix}$$

$$C = \begin{bmatrix} -h\sin q_2\,\dot q_2 & -h\sin q_2(\dot q_1+\dot q_2)\\ h\sin q_2\,\dot q_1 & 0\end{bmatrix}$$

$$G = \begin{bmatrix} -p\sin q_1 - s\sin(q_1+q_2)\\ -s\sin(q_1+q_2)\end{bmatrix}$$

The modeling PDF writes $M$ as $D$. They are the same matrix.

## Form to code

Adding viscous friction, solve $M\ddot q = w$ (in MATLAB, `qdd = M\w`):

$$w_1 = \tau + h\sin q_2(2\dot q_1\dot q_2 + \dot q_2^2) + p\sin q_1 + s\sin(q_1+q_2) - b_1\dot q_1$$

$$w_2 = -h\sin q_2\,\dot q_1^2 + s\sin(q_1+q_2) - b_2\dot q_2$$

Then $\dot x = [\dot q_1,\ \dot q_2,\ \ddot q_1,\ \ddot q_2]^T$.

Energy obeys $\dot E = \tau\dot q_1 - b_1\dot q_1^2 - b_2\dot q_2^2$. It is constant when $\tau = b_1 = b_2 = 0$.

## Status and what is next

The equations come from `pendubot-modeling.pdf` in the portfolio. They were re-derived from the kinematics with a symbolic solver and matched.

Done so far, checked in MATLAB R2026b: `params.m`, `pendubot_dynamics.m` and `validate_plant.m` (all six checks passed, with placeholder masses). Simulink, Control System, Fuzzy Logic, Model Predictive Control, Optimization, Simscape and Simscape Multibody are installed on Wesley's Mac.

For the partner, in order:

1. Read through this derivation and check it by hand where you want to.
2. Replace the six `TODO CAD` values in `matlab/params.m`, and change `p.massSource` to say where they came from. For each link: mass, distance from the driving joint to the center of mass, and inertia about the center of mass, about the axis parallel to the joint. Count everything that moves with the link, including encoder 2 and the coupling on link 1. Until then they are solid-bar estimates, not CAD values.
3. Run `matlab/validate_plant.m` again with the CAD values. Every line should say PASS.
4. Simulink plant: from the `simulink` folder run `build_plant_model`, then `test_simulink_plant`. Every line should say PASS.
5. Next is energy swing-up with switching to the balance controller.

The 3 N·m torque limit and the 0.002 N·m·s/rad shoulder friction in `params.m` are assumptions, not motor data.
