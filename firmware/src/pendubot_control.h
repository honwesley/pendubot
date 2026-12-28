/* PENDUBOT_CONTROL  The Pendubot controllers in plain C. No dynamic memory, no OS, no libraries but math.h.
 *
 * SIGN AND STATE CONVENTION (same as the MATLAB code; from pendubot-modeling.pdf, sec. 1.1)
 *   q1  absolute angle of link 1 from vertically UP          [rad]
 *   q2  angle of link 2 RELATIVE to link 1                   [rad]
 *   Positive angles rotate from up (+y) toward +x (clockwise as drawn).
 *   x = {q1, q2, q1dot, q2dot},  torque on joint 1 only [N*m]
 *   Upright: {0,0,0,0}.  Hanging: {pi,0,0,0}.
 *
 * This is a translation of hybrid_controller.m and the functions it calls. Change both together.
 */
#ifndef PENDUBOT_CONTROL_H
#define PENDUBOT_CONTROL_H

/* The chip has single-precision hardware, so float is the default. PB_DOUBLE is only for
 * testing on a computer: it separates translation mistakes from rounding. */
#ifdef PB_DOUBLE
typedef double pb_real;
#define PB_NUM(x) (x)
#else
typedef float pb_real;
#define PB_NUM(x) (x##f)
#endif

#include "pendubot_gains.h"     /* written by firmware/matlab/export_gains.m */

typedef enum { PB_LQR = 0, PB_PID = 1, PB_FUZZY = 2, PB_NMPC = 3 } pendubot_kind;

typedef struct {
    pendubot_kind kind;                 /* balance controller */
    int     mode;                       /* 0 = swing-up, 1 = balance */
    pb_real integral;                   /* PID memory [rad*s] */
    pb_real plan[PB_NMPC_BLOCKS];       /* NMPC plan [N*m] */
    int     countdown;                  /* control steps until the next NMPC solve */
} pendubot_state;

/* Start in swing-up with empty memory. */
void pendubot_init(pendubot_state *s, pendubot_kind kind);

/* Call once every PB_TS seconds. Returns the torque [N*m], limited to +-PB_TAU_MAX. */
pb_real pendubot_step(const pb_real x[4], pendubot_state *s);

/* Building blocks, shared with the test programs. */
void    pendubot_dynamics(const pb_real x[4], pb_real tau, pb_real xdot[4]);
pb_real pendubot_energy(const pb_real x[4]);

#endif
