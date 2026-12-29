# Controller constants for the C code

For Joyce, section 9. These are the tuned gains from step 18.1, with the names used in `firmware/src/pendubot_gains.h`.

**Status: final, 2026-12-29.** `compare_tuned` and `export_tuned_gains` have run in Wesley's MATLAB with these values. Results are in `results/tuned_standard.csv`, `tuned_starts.csv` and `tuned.png`.

**Don't type these in by hand.** Four headers with full precision are already in `firmware/tuned/`, written by `matlab/export_tuned_gains.m`:
`pendubot_gains_lqr.h`, `pendubot_gains_pid.h`, `pendubot_gains_fuzzy.h` and `pendubot_gains_nmpc.h`.

## Default and tuned gains

There are two sets. **Default** is `controller_params.m`, exported by `firmware/matlab/export_gains.m`. **Tuned** is `controller_params_tuned.m`, exported by `matlab/export_tuned_gains.m`. The tables show both.

The default set changed on 2026-12-29: the elbow got friction, and the swing-up became gentler (it was kp 6, kd 4, ke 80, kx 8). Run `export_gains` again to update `firmware/src/pendubot_gains.h`.

## What the tuned gains change

- **There is one header per controller.** K, P, Q, R, Vcatch and Vlose now differ between controllers, and the current header holds only one set. To build one controller, copy its header over `src/pendubot_gains.h`. To switch controllers while running, the C code needs one set of these constants per controller, picked by `s->kind`.
- **`export_gains.m` does not pick up the tuned gains.** It writes the default ones, on purpose.
- **No control law changed.** The fuzzy rule table and label positions, the PID integral limit (0.5 rad s) and the solver steps are the same as in `pendubot_control.c`.
- **The elbow now has friction in both sets**, `PB_B2` = 0.0014, an assumption. It was 0 before 2026-12-29. The C code already uses `PB_B2`.
- **The look-ahead is longer**, 250 steps instead of 200, so it takes 25% more time on the chip. It already didn't fit in its time slot in the firmware draft.

The C draft in `firmware/src` compiles with all four headers. From hanging, its swing-up settles within 0.03 s of the model's time for every controller, in single and double precision.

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

### Swing-up

| C name | MATLAB name | Tuned | Default | Unit |
|---|---|---|---|---|
| `PB_KP` | `c.kp` | 7 | 4 | 1/s² |
| `PB_KD` | `c.kd` | 12 | 1.6 | 1/s |
| `PB_KE` | `c.ke` | 27 | 4.6 | 1/(J s) |
| `PB_KX` | `c.kx` | 12 | 3 | 1/(J s) |
| `PB_KICK` | `c.kick` | 8 | 8 | rad/s² |

## Different for each controller

| C name | MATLAB name | LQR | PID | Fuzzy | NMPC | Default, all four |
|---|---|---|---|---|---|---|
| `PB_VCATCH` | `c.Vcatch` | 30 | 30 | 55 | 180 | 40 |
| `PB_VLOSE` | `c.Vlose` | 53 | 55 | 55 | 450 | 120 |
| `PB_PREDICT_STEPS` | `c.Tpredict/0.002` | 250 | 250 | 250 | 250 | 200 |
| `PB_Q` | `diag(c.Q)` | 5, 16, 0.4, 0.4 | 5, 16, 0.4, 0.4 | 4, 19, 0.35, 0.35 | 10, 80, 0.4, 0.4 | 10, 40, 1, 1 |
| `PB_R` | `c.R` | 2 | 2 | 2 | 6 | 2 |
| `PB_K` | `c.K` | -19.9087, -17.5179, -4.40655, -2.31705 | -19.9087, -17.5179, -4.40655, -2.31705 | -19.9975, -17.4623, -4.42571, -2.29741 | -27, -25, -4.8, -2.6 | -30.2959, -26.1972, -6.68022, -3.50323 |

`PB_PREDICT_H` stays 0.002 s. P and chol(P) are 4 by 4, so they are only in the headers.

- **LQR:** torque = -K z.
- **PID:** uses its own five gains below. K, Q and R only matter for P, which sets when it switches.
- **Fuzzy:** K forms its two inputs.
- **NMPC:** K is the inner gain in its prediction and in the look-ahead. It was searched for directly and is **not** the LQR gain for its Q and R, so don't recompute it.

## PID

| C name | MATLAB name | Tuned | Default | Unit |
|---|---|---|---|---|
| `PB_PID_KP1` | `c.pid.kp1` | 1.8 | 3.2789 | N m/rad |
| `PB_PID_KD1` | `c.pid.kd1` | 1.6 | 2.58753 | N m s/rad |
| `PB_PID_KP2` | `c.pid.kp2` | 16 | 25.21231 | N m/rad |
| `PB_PID_KD2` | `c.pid.kd2` | 2 | 3.42211 | N m s/rad |
| `PB_PID_KI1` | `c.pid.ki1` | 0.2 | 2 | N m/(rad s) |

Gains 1 act on link 1. Gains 2 act on link 2's absolute angle, q1 + q2.

## Fuzzy

| C name | MATLAB name | Tuned | Default | Unit |
|---|---|---|---|---|
| `PB_FUZZY_SCALE` | `c.fuzzyScale` | 30 | same | N m |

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
| Median swing-up time, 50 starts [s] | 2.12 to 1.70 | 5.34 to 2.98 | 1.84 to 1.78 | 1.44 to 1.42 |
| Median swing-up time, 100 fast starts [s] | 2.51 to 2.33 | 5.21 to 2.78 | 2.49 to 2.27 | 2.01 to 1.42 |
| Balance starts saved, of 100 | 67 to 66 | 70 to 69 | 68 to 66 | 76 to 83 |
| Balance starts still up with 20 ms delay, of 50 | 23 to 24 | 36 to 32 | 23 to 22 | 32 to 17 |
| Swing-ups with the arm up to 30% different, of 50 | 43 to 48 | 45 to 50 | 36 to 41 | 46 to 46 |

Every swing-up works in the first two rows, with both sets.

## Where these come from

The tuned gains are in `matlab/controller_params_tuned.m`. The arm, friction and torque limit are in `matlab/params.m`. If any value changes, run `export_tuned_gains` again and update this page.
