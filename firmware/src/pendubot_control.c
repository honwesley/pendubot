/* See pendubot_control.h for the sign and state convention. */
#include "pendubot_control.h"
#include <math.h>
#include <string.h>

#ifdef PB_DOUBLE
#define SIN sin
#define COS cos
#define ATAN2 atan2
#define FABS fabs
#define SQRT sqrt
#else
#define SIN sinf
#define COS cosf
#define ATAN2 atan2f
#define FABS fabsf
#define SQRT sqrtf
#endif

/* Configurable balance prediction timestep. */
#if defined(PB_MEDIUM_LOOKAHEAD)
#define LOOKAHEAD_H      PB_NUM(0.005)
#define LOOKAHEAD_STEPS  80
#define LOOKAHEAD_PID_DT LOOKAHEAD_H
#elif defined(PB_FAST_LOOKAHEAD)
#define LOOKAHEAD_H      PB_NUM(0.01)
#define LOOKAHEAD_STEPS  40
#define LOOKAHEAD_PID_DT LOOKAHEAD_H
#else
#define LOOKAHEAD_H      PB_PREDICT_H
#define LOOKAHEAD_STEPS  PB_PREDICT_STEPS
#define LOOKAHEAD_PID_DT PB_TS
#endif

/* Optional reduced-iteration NMPC optimizer. */
#ifdef PB_NMPC_ONE_ITER
#undef PB_NMPC_ITERS
#define PB_NMPC_ITERS 1
#endif

#define NB     PB_NMPC_BLOCKS
#define NLINE  5
#define NRES   (5*NB*PB_NMPC_PER + 4)

static const pb_real K[4]     = PB_K;
static const pb_real P[4][4]  = PB_P;
static const pb_real CH[4][4] = PB_CHOLP;        /* upper triangular, CH'*CH = P */
static const pb_real Qd[4]    = PB_Q;

static pb_real clamp(pb_real v, pb_real lim)
{
    return v > lim ? lim : (v < -lim ? -lim : v);
}

static pb_real wrap(pb_real a)
{
    return ATAN2(SIN(a), COS(a));
}

static void wrap_state(const pb_real x[4], pb_real z[4])
{
    z[0] = wrap(x[0]);  z[1] = wrap(x[1]);  z[2] = x[2];  z[3] = x[3];
}

/* LQR cost-to-go V = z'*P*z, small near upright */
static pb_real cost_to_go(const pb_real z[4])
{
    pb_real v = 0;
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++)
            v += z[i]*P[i][j]*z[j];
    return v;
}

static pb_real lqr(const pb_real z[4])
{
    return -(K[0]*z[0] + K[1]*z[1] + K[2]*z[2] + K[3]*z[3]);
}

/* pendubot_dynamics.m without the disturbance input. tau is NOT limited here. */
void pendubot_dynamics(const pb_real x[4], pb_real tau, pb_real xdot[4])
{
    pb_real s2 = SIN(x[1]), c2 = COS(x[1]), s12 = SIN(x[0] + x[1]);
    pb_real q1d = x[2], q2d = x[3];
    pb_real m12 = PB_D + PB_H*c2;
    pb_real m11 = PB_A + PB_D + 2*PB_H*c2;
    pb_real w1 = tau + PB_H*s2*(2*q1d*q2d + q2d*q2d) + PB_PG*SIN(x[0]) + PB_SG*s12 - PB_B1*q1d;
    pb_real w2 = -PB_H*s2*q1d*q1d + PB_SG*s12 - PB_B2*q2d;
    pb_real inv = 1/(m11*PB_D - m12*m12);
    xdot[0] = q1d;
    xdot[1] = q2d;
    xdot[2] = (PB_D*w1 - m12*w2)*inv;
    xdot[3] = (m11*w2 - m12*w1)*inv;
}

/* One Runge-Kutta step with constant torque */
static void rk4(pb_real x[4], pb_real tau, pb_real h)
{
    pb_real k1[4], k2[4], k3[4], k4[4], y[4];
    int i;
    pendubot_dynamics(x, tau, k1);
    for (i = 0; i < 4; i++) y[i] = x[i] + h/2*k1[i];
    pendubot_dynamics(y, tau, k2);
    for (i = 0; i < 4; i++) y[i] = x[i] + h/2*k2[i];
    pendubot_dynamics(y, tau, k3);
    for (i = 0; i < 4; i++) y[i] = x[i] + h*k3[i];
    pendubot_dynamics(y, tau, k4);
    for (i = 0; i < 4; i++) x[i] += h/6*(k1[i] + 2*k2[i] + 2*k3[i] + k4[i]);
}

pb_real pendubot_energy(const pb_real x[4])
{
    pb_real c2 = COS(x[1]);
    return PB_NUM(0.5)*(PB_A + PB_D + 2*PB_H*c2)*x[2]*x[2]
         + (PB_D + PB_H*c2)*x[2]*x[3]
         + PB_NUM(0.5)*PB_D*x[3]*x[3]
         + PB_PG*COS(x[0]) + PB_SG*COS(x[0] + x[1]);
}

/* swingup_control.m */
static pb_real swingup(const pb_real x[4])
{
    pb_real q1 = wrap(x[0]), q1d = x[2], q2d = x[3];
    pb_real s2 = SIN(x[1]), c2 = COS(x[1]), s12 = SIN(x[0] + x[1]);
    pb_real eerr = PB_ETOP - pendubot_energy(x);         /* positive means too little energy */
    pb_real v = -PB_KP*q1 - PB_KD*q1d + eerr*(PB_KE*q1d + PB_KX*q2d);
    pb_real m11, m12, q2dd;
    if (FABS(q1d) < PB_NUM(0.05) && FABS(q2d) < PB_NUM(0.05) && FABS(eerr) > PB_NUM(0.2))
        v += PB_KICK;                                    /* start moving from rest */
    m11 = PB_A + PB_D + 2*PB_H*c2;
    m12 = PB_D + PB_H*c2;
    q2dd = (-m12*v - PB_H*s2*q1d*q1d + PB_SG*s12 - PB_B2*q2d)/PB_D;
    return m11*v + m12*q2dd - PB_H*s2*(2*q1d*q2d + q2d*q2d)
         - PB_PG*SIN(x[0]) - PB_SG*s12 + PB_B1*q1d;
}

/* fuzzy_torque.m: 25 rules, min AND, weighted average */
static void member(pb_real v, pb_real m[5])
{
    static const pb_real pk[5] = { -1, PB_NUM(-0.4), 0, PB_NUM(0.4), 1 };
    int i = 0;
    pb_real f;
    while (i < 3 && v > pk[i+1]) i++;
    f = (v - pk[i])/(pk[i+1] - pk[i]);
    m[0] = m[1] = m[2] = m[3] = m[4] = 0;
    m[i] = 1 - f;  m[i+1] = f;
}

static pb_real fuzzy(const pb_real z[4])
{
    static const pb_real out[5] = { -1, PB_NUM(-0.5), 0, PB_NUM(0.5), 1 };
    pb_real me[5], md[5], num = 0, den = 0;
    member(clamp(-(K[0]*z[0] + K[1]*z[1])/PB_FUZZY_SCALE, 1), me);
    member(clamp(-(K[2]*z[2] + K[3]*z[3])/PB_FUZZY_SCALE, 1), md);
    for (int i = 0; i < 5; i++)
        for (int j = 0; j < 5; j++) {
            int r = i + j - 2;                           /* the rule table, limited to 0..4 */
            pb_real w = me[i] < md[j] ? me[i] : md[j];
            r = r < 0 ? 0 : (r > 4 ? 4 : r);
            num += w*out[r];
            den += w;
        }
    return PB_FUZZY_SCALE*num/den;
}

/* nmpc_predict.m for one plan. r may be NULL. Returns the cost J. */
static pb_real nmpc_predict_from(
    const pb_real z[4],
    const pb_real v[NB],
    pb_real *r,
    pb_real base[NB],
    int start,
    pb_real (*prefix)[4])
{
    pb_real x[4], e[4], J = 0, t;

    pb_real wq[4], wr = SQRT(PB_NMPC_H*PB_R);

    int n = 5 * start * PB_NMPC_PER;

    memcpy(x, z, sizeof x);

    for (int i = 0; i < 4; i++)
        wq[i] = SQRT(PB_NMPC_H*Qd[i]);

    for (int b = start; b < NB; b++) {

        if (prefix)
            memcpy(prefix[b], x, sizeof x);

        base[b] = 0;

        for (int j = 0; j < PB_NMPC_PER; j++) {

            pb_real ub, u;

            wrap_state(x, e);

            ub = clamp(lqr(e), PB_TAU_MAX);

            u = clamp(ub + v[b], PB_TAU_MAX);

            base[b] += ub/PB_NMPC_PER;

            for (int i = 0; i < 4; i++) {
                t = wq[i]*e[i];
                J += t*t;

                if (r)
                    r[n+i] = t;
            }

            t = wr*u;
            J += t*t;

            if (r)
                r[n+4] = t;

            n += 5;

            rk4(x, u, PB_NMPC_H);
        }
    }

    wrap_state(x, e);

    for (int i = 0; i < 4; i++) {

        t = 0;

        for (int j = i; j < 4; j++)
            t += CH[i][j]*e[j];

        J += t*t;

        if (r)
            r[n+i] = t;
    }

    return J;
}

static pb_real nmpc_predict(
    const pb_real z[4],
    const pb_real v[NB],
    pb_real *r,
    pb_real base[NB])
{
    return nmpc_predict_from(
        z, v, r, base, 0, NULL);
}

/* Solve A*y = b for symmetric positive definite A, by Cholesky. Overwrites both. */
static void solve_spd(pb_real A[NB][NB], pb_real b[NB])
{
    int i, j, k;
    for (j = 0; j < NB; j++) {
        for (k = 0; k < j; k++) A[j][j] -= A[j][k]*A[j][k];
        A[j][j] = SQRT(A[j][j]);
        for (i = j + 1; i < NB; i++) {
            for (k = 0; k < j; k++) A[i][j] -= A[i][k]*A[j][k];
            A[i][j] /= A[j][j];
        }
    }
    for (i = 0; i < NB; i++) {
        for (k = 0; k < i; k++) b[i] -= A[i][k]*b[k];
        b[i] /= A[i][i];
    }
    for (i = NB - 1; i >= 0; i--) {
        for (k = i + 1; k < NB; k++) b[i] -= A[k][i]*b[k];
        b[i] /= A[i][i];
    }
}

/* nmpc_solve.m: Gauss-Newton with a line search. v is the old plan in, the new plan out. */
static void nmpc_solve(const pb_real z[4], pb_real v[NB])
{
    static const pb_real step[NLINE] = { 1, PB_NUM(0.5), PB_NUM(0.25), PB_NUM(0.1), PB_NUM(0.03) };
    static pb_real r[NRES], G[NB][NRES];                 /* 15 KB in float, so not on the stack */
    pb_real H[NB][NB], g[NB], w[NB], best[NB], base[NB], tmp[NB], J, Jv, Jt, tr;
    const pb_real zero[NB] = { 0 };
    int i, j, k, it;

#ifdef PB_NMPC_REUSE_PREFIX
    pb_real prefix[NB][4];
#endif

    J  = nmpc_predict(z, v, NULL, tmp);
    if (nmpc_predict(z, zero, NULL, tmp) < J)            /* the old plan against plain LQR */
        memcpy(v, zero, sizeof zero);
    for (it = 0; it < PB_NMPC_ITERS; it++) {

#ifdef PB_NMPC_REUSE_PREFIX
        Jv = nmpc_predict_from(
            z, v, r, base, 0, prefix);
#else
        Jv = nmpc_predict(z, v, r, base);
#endif

        for (i = 0; i < NB; i++) {                       /* numerical Jacobian */
            pb_real e = base[i] + v[i] >= 0 ? PB_NUM(-0.01) : PB_NUM(0.01);
            memcpy(w, v, sizeof w);
            w[i] += e;
#ifdef PB_NMPC_REUSE_PREFIX

            int first = 5 * i * PB_NMPC_PER;

            nmpc_predict_from(
                prefix[i], w, G[i], tmp, i, NULL);

            for (k = 0; k < first; k++)
                G[i][k] = 0;

            for (k = first; k < NRES; k++)
                G[i][k] = (G[i][k] - r[k])/e;

#else

            nmpc_predict(z, w, G[i], tmp);

            for (k = 0; k < NRES; k++)
                G[i][k] = (G[i][k] - r[k])/e;

#endif
        }
        tr = 0;
        for (i = 0; i < NB; i++) {
            g[i] = 0;
            for (k = 0; k < NRES; k++) g[i] -= G[i][k]*r[k];
            for (j = 0; j <= i; j++) {
                pb_real s = 0;
                for (k = 0; k < NRES; k++) s += G[i][k]*G[j][k];
                H[i][j] = H[j][i] = s;
            }
            tr += H[i][i];
        }
        tr = tr/NB > PB_NUM(1e-6) ? tr/NB : PB_NUM(1e-6);
        for (i = 0; i < NB; i++) H[i][i] += PB_NUM(1e-3)*tr;
        solve_spd(H, g);
        J = 0;
        for (k = 0; k < NLINE; k++) {
            for (i = 0; i < NB; i++) w[i] = clamp(v[i] + step[k]*g[i], 2*PB_TAU_MAX);
            Jt = nmpc_predict(z, w, NULL, tmp);
            if (k == 0 || Jt < J) { J = Jt;  memcpy(best, w, sizeof w); }
        }
        if (J >= Jv*(1 - PB_NUM(1e-6))) return;          /* no more improvement, keep v */
        memcpy(v, best, sizeof best);
    }
}

/* balance_torque.m. z has wrapped angles. The result is not limited yet. */
static pb_real balance(const pb_real z[4], pendubot_state *s,
                       pb_real dt)
{
    switch (s->kind) {
    case PB_PID: {
        pb_real a2 = z[0] + z[1], w2 = z[2] + z[3];      /* link 2 ABSOLUTE angle and rate */
        s->integral = clamp(s->integral + z[0]*dt, PB_NUM(0.5));
        return PB_PID_KP1*z[0] + PB_PID_KD1*z[2] + PB_PID_KP2*a2 + PB_PID_KD2*w2
             + PB_PID_KI1*s->integral;
    }
    case PB_FUZZY:
        return fuzzy(z);
    case PB_NMPC:
        if (s->countdown <= 0) {
            nmpc_solve(z, s->plan);
            s->countdown = PB_NMPC_EVERY;
        }
        s->countdown--;
        return clamp(lqr(z), PB_TAU_MAX) + s->plan[0];
    default:
        return lqr(z);
    }
}

static void clear_memory(pendubot_state *s)
{
    s->integral = 0;
    s->countdown = 0;
    memset(s->plan, 0, sizeof s->plan);
}

/* can_balance.m: would this controller hold from here? */
static int can_balance(const pb_real z[4], pendubot_kind kind)
{
    pendubot_state s;
    pb_real x[4], e[4], V0 = cost_to_go(z);

    pendubot_init(&s, kind == PB_NMPC ? PB_LQR : kind);
    memcpy(x, z, sizeof x);

    for (int k = 0; k < LOOKAHEAD_STEPS; k++) {
        wrap_state(x, e);

        if (cost_to_go(e) > PB_VLOSE)
            return 0;

        rk4(x, clamp(balance(e, &s, LOOKAHEAD_PID_DT), PB_TAU_MAX),
            LOOKAHEAD_H);
    }

    wrap_state(x, e);
    return cost_to_go(e) <= V0;
}

void pendubot_init(pendubot_state *s, pendubot_kind kind)
{
    s->kind = kind;
    s->mode = 0;
    clear_memory(s);
}

/* hybrid_controller.m */
pb_real pendubot_step(const pb_real x[4], pendubot_state *s)
{
    pb_real z[4], V;
    wrap_state(x, z);
    V = cost_to_go(z);
    if (s->mode == 0 && V < PB_VCATCH && can_balance(z, s->kind)) {
        s->mode = 1;
        clear_memory(s);
    } else if (s->mode == 1 && V > PB_VLOSE) {
        s->mode = 0;
    }
    return clamp(
        s->mode == 1 ? balance(z, s, PB_TS) : swingup(x),
        PB_TAU_MAX
    );
}
