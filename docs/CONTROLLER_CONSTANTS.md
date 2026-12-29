# Controller constants for the C code

For Joyce, section 9. These are the tuned gains from step 18.1, with the names used in `firmware/src/pendubot_gains.h`.

**Status: final, 2026-12-29.** These faster gains replace an earlier tuned set from the same day. `compare_tuned` and `export_tuned_gains` have run in Wesley's MATLAB with these values. Results are in `results/tuned_standard.csv`, `tuned_starts.csv` and `tuned.png`.

**Don't type these in by hand.** Four headers with full precision are already in `firmware/tuned/`, written by `matlab/export_tuned_gains.m`:
`pendubot_gains_lqr.h`, `pendubot_gains_pid.h`, `pendubot_gains_fuzzy.h` and `pendubot_gains_nmpc.h`.

## Default and tuned gains

There are two sets. **Default** is `controller_params.m`, exported by `firmware/matlab/export_gains.m`. **Tuned** is `controller_params_tuned.m`, exported by `matlab/export_tuned_gains.m`. The tables show both.

The default set changed on 2026-12-29: the elbow got friction, and the swing-up became gentler (it was kp 6, kd 4, ke 80, kx 8). `firmware/src/pendubot_gains.h` already has the new default.

## What the tuned gains change

- **There is one header per controller.** K, P, Q, R, Vcatch, Vlose, the look-ahead and the swing-up gains now differ between controllers, and the current header holds only one set. To build one controller, copy its header over `src/pendubot_gains.h`. To switch controllers while running, the C code needs one set of these constants per controller, picked by `s->kind`.
- **`export_gains.m` does not pick up the tuned gains.** It writes the default ones, on purpose.
- **No control law changed.** The fuzzy rule table and label positions, the PID integral limit (0.5 rad s) and the solver steps are the same as in `pendubot_control.c`.
- **The elbow now has friction in both sets**, `PB_B2` = 0.0014, an assumption. It was 0 before 2026-12-29. The C code already uses `PB_B2`.
- **The look-ahead length differs.** LQR 280 steps, PID 120, fuzzy 320, NMPC 120. The default is 200. It didn't fit in its time slot in the first firmware draft, so LQR and fuzzy need more time on the chip and PID and NMPC less.
- **The shorter look-ahead modes are fixed at 0.4 s.** `PB_MEDIUM_LOOKAHEAD` and `PB_FAST_LOOKAHEAD` in `pendubot_control.c` ignore `PB_PREDICT_STEPS`. With these gains they still swing up, but later: up to 2.12 s for PID and 1.62 s for NMPC.

The C code in `firmware/src` compiles with all four headers. From hanging, in a test outside MATLAB, it settles at the model's times in double precision: 1.62, 1.38, 1.51 and 0.99 s. In single precision it takes 1.62, 1.26, 1.73 and 0.98 s. The gap comes from rounding, because these gains catch the arm at slightly different moments.

Units: angles in rad, speeds in rad/s, torque in N m. State order: q1, q2, q1dot, q2dot. Convention: q1 from vertically up, q2 relative to link 1.

## Same for all four controllers

### Arm and timing

Masses, friction and the torque limit are assumptions, nothing was measured.

| C name | MATLAB name | Tuned | Default | Unit |
|---|---|---|---|---|
| `PB_A` | `p.a` | 0.0253291 | same | kg m² |
| `PB_D` | `p.d` | 0.00633227 | same | kg m² |
| `PB_H` | `p.h` | 0.0094984 | same | kg m² |
| `PB_PG` | `p.p` | 1.00049 | same | N m |
| `PB_SG` | `p.s` | 0.333498 | same | N m |
| `PB_ETOP` | `p.Etop` | 1.33399 | same | J |
| `PB_B1` | `p.b1` | 0.002 | same | N m s/rad |
| `PB_B2` | `p.b2` | 0.0014 | same | N m s/rad |
| `PB_TAU_MAX` | `p.tauMax` | 3 | same | N m |
| `PB_TS` | `p.Ts` | 0.001 | same | s |

## Different for each controller

| C name | MATLAB name | LQR | PID | Fuzzy | NMPC | Default, all four |
|---|---|---|---|---|---|---|
| `PB_KP` | `c.kp` | 3.44 | 22.1 | 4.38 | 7.09 | 4 |
| `PB_KD` | `c.kd` | 16.8 | 18.5 | 25.5 | 11.6 | 1.6 |
| `PB_KE` | `c.ke` | 232 | 77.9 | 104 | 35.2 | 4.6 |
| `PB_KX` | `c.kx` | 17.5 | 15.1 | 19.6 | 7.69 | 3 |
| `PB_KICK` | `c.kick` | 3.26 | 13 | 11.2 | 4.27 | 8 |
| `PB_VCATCH` | `c.Vcatch` | 31.8 | 42.2 | 75.3 | 229 | 40 |
| `PB_VLOSE` | `c.Vlose` | 31.8 | 42.2 | 75.3 | 806 | 120 |
| `PB_PREDICT_STEPS` | `c.Tpredict/0.002` | 280 | 120 | 320 | 120 | 200 |
| `PB_Q` | `diag(c.Q)` | 15.2, 12.9, 0.25, 0.464 | 6.43, 11, 0.292, 0.201 | 6, 18.8, 0.222, 0.324 | 14.2, 93.2, 0.355, 0.583 | 10, 40, 1, 1 |
| `PB_R` | `c.R` | 2 | 2 | 2 | 6 | 2 |
| `PB_K` | `c.K` | -21.1204, -18.2413, -4.63595, -2.42807 | -16.8042, -14.6876, -3.71995, -1.92041 | -19.7951, -17.1348, -4.36896, -2.25031 | -15.5, -17.4, -3.41, -2.05 | -30.2959, -26.1972, -6.68022, -3.50323 |

Swing-up units: kp 1/s², kd 1/s, ke and kx 1/(J s), kick rad/s². `PB_PREDICT_H` stays 0.002 s. P and chol(P) are 4 by 4, so they are only in the headers.

- **LQR:** torque = -K z.
- **PID:** uses its own five gains below. K, Q and R only matter for P, which sets when it switches.
- **Fuzzy:** K forms its two inputs.
- **NMPC:** K is the inner gain in its prediction and in the look-ahead. It was searched for directly and is **not** the LQR gain for its Q and R, so don't recompute it.

## PID

| C name | MATLAB name | Tuned | Default | Unit |
|---|---|---|---|---|
| `PB_PID_KP1` | `c.pid.kp1` | 1.1 | 3.2789 | N m/rad |
| `PB_PID_KD1` | `c.pid.kd1` | 1.09 | 2.58753 | N m s/rad |
| `PB_PID_KP2` | `c.pid.kp2` | 10.1 | 25.21231 | N m/rad |
| `PB_PID_KD2` | `c.pid.kd2` | 1.35 | 3.42211 | N m s/rad |
| `PB_PID_KI1` | `c.pid.ki1` | 0.0679 | 2 | N m/(rad s) |

Gains 1 act on link 1. Gains 2 act on link 2's absolute angle, q1 + q2.

## Fuzzy

| C name | MATLAB name | Tuned | Default | Unit |
|---|---|---|---|---|
| `PB_FUZZY_SCALE` | `c.fuzzyScale` | 114 | 30 | N m |

## NMPC

| C name | MATLAB name | Tuned | Default | Unit |
|---|---|---|---|---|
| `PB_NMPC_H` | `c.nmpc.h` | 0.005 | same | s |
| `PB_NMPC_BLOCKS` | `c.nmpc.blocks` | 8 | same | torque changes |
| `PB_NMPC_ITERS` | `c.nmpc.iters` | 3 | same | most per solve |
| `PB_NMPC_PER` | `horizon/blocks/h` | 10 | same | steps per block |
| `PB_NMPC_EVERY` | `c.nmpc.Ts/p.Ts` | 10 | same | control steps |

## How they compare

From Wesley's MATLAB, default to tuned. Starts saved means settled within 2 degrees.

| Test | LQR | PID | Fuzzy | NMPC |
|---|---|---|---|---|
| Median swing-up time, 50 starts [s] | 2.12 to 1.56 | 5.34 to 1.46 | 1.84 to 1.46 | 1.44 to 1.00 |
| Slowest swing-up, 50 starts [s] | 2.67 to 6.39 | 5.65 to 3.76 | 2.66 to 4.66 | 1.85 to 1.62 |
| Most link 2 turns, 50 starts | 1.2 to 9.4 | 1.1 to 5.0 | 2.0 to 6.9 | 0.6 to 1.3 |
| Median swing-up time, 100 fast starts [s] | 2.51 to 1.71 | 5.21 to 1.75 | 2.49 to 1.66 | 2.01 to 1.18 |
| Balance starts saved, of 100 | 67 to 66 | 70 to 66 | 68 to 66 | 76 to 85 |
| Balance starts still up with 20 ms delay, of 50 | 23 to 23 | 36 to 32 | 23 to 21 | 32 to 18 |
| Swing-ups with the arm up to 30% different, of 50 | 43 to 47 | 45 to 48 | 36 to 46 | 46 to 46 |

Every swing-up from the 50 and the 100 starts works, with both sets. The tuned set is faster on a typical start, but from near hanging its worst run is slower for LQR and fuzzy, and link 2 can spin more for all four.

## Where these come from

The tuned gains are in `matlab/controller_params_tuned.m`. The arm, friction and torque limit are in `matlab/params.m`. If any value changes, run `export_tuned_gains` again and update this page.
