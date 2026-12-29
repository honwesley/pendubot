/* PENDUBOT_HOST  Runs the C controller on a computer, for comparison with MATLAB.
 *
 *   pendubot_host replay in.bin out.bin
 *       in:  doubles, 7 per step: kind, reset, mode, q1, q2, q1dot, q2dot
 *            reset = 1 clears the memory and sets the mode first. Otherwise mode is ignored.
 *       out: doubles, 2 per step: torque, mode
 *   pendubot_host sim kind T q1 q2 q1dot q2dot out.bin
 *       Closed loop with the plant in double precision, 1 kHz control, Runge-Kutta.
 *       out: doubles, 7 per step: t, q1, q2, q1dot, q2dot, torque, mode
 *
 * Convention: see pendubot_control.h.
 */
#include "pendubot_control.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* From here on the PB_ constants are double, whatever the controller uses. */
#undef  PB_NUM
#define PB_NUM(x) (x)

static void plant(const double x[4], double tau, double disturbance, double xd[4])
{
    double s2 = sin(x[1]), c2 = cos(x[1]), s12 = sin(x[0] + x[1]);
    double m11 = PB_A + PB_D + 2*PB_H*c2, m12 = PB_D + PB_H*c2, det = m11*PB_D - m12*m12;
    double w1 = tau + PB_H*s2*(2*x[2]*x[3] + x[3]*x[3]) + PB_PG*sin(x[0]) + PB_SG*s12 - PB_B1*x[2];
    double w2 = disturbance - PB_H*s2*x[2]*x[2] + PB_SG*s12 - PB_B2*x[3];
    xd[0] = x[2];
    xd[1] = x[3];
    xd[2] = (PB_D*w1 - m12*w2)/det;
    xd[3] = (m11*w2 - m12*w1)/det;
}

static void plant_step(double x[4], double tau, double disturbance, double h)
{
    double k[4][4], y[4];
    static const double a[4] = { 0, 0.5, 0.5, 1 };
    for (int s = 0; s < 4; s++) {
        for (int i = 0; i < 4; i++) y[i] = x[i] + (s ? h*a[s]*k[s-1][i] : 0);
        plant(y, tau, disturbance, k[s]);
    }
    for (int i = 0; i < 4; i++) x[i] += h/6*(k[0][i] + 2*k[1][i] + 2*k[2][i] + k[3][i]);
}

static double control(const double x[4], pendubot_state *s)
{
    pb_real xr[4];
    for (int i = 0; i < 4; i++) xr[i] = (pb_real)x[i];
    return (double)pendubot_step(xr, s);
}

static FILE *open_or_die(const char *name, const char *how)
{
    FILE *f = fopen(name, how);
    if (!f) { perror(name); exit(1); }
    return f;
}

int main(int argc, char **argv)
{
    pendubot_state s;
    pendubot_init(&s, PB_LQR);
    if (argc == 4 && !strcmp(argv[1], "replay")) {
        FILE *in = open_or_die(argv[2], "rb"), *out = open_or_die(argv[3], "wb");
        double v[7], r[2];
        while (fread(v, sizeof v[0], 7, in) == 7) {
            if (v[1] > 0) { pendubot_init(&s, (pendubot_kind)(int)v[0]);  s.mode = (int)v[2]; }
            r[0] = control(v + 3, &s);
            r[1] = s.mode;
            fwrite(r, sizeof r[0], 2, out);
        }
        fclose(in);
        return fclose(out) != 0;
    }
    if ((argc == 9 || argc == 12) && !strcmp(argv[1], "sim")) {
        double push_start = argc == 12 ? atof(argv[9]) : 0;
        double push_end = argc == 12 ? atof(argv[10]) : 0;
        double push_tau = argc == 12 ? atof(argv[11]) : 0;
        FILE *out = open_or_die(argv[8], "wb");
        double x[4], row[7];
        long n = lround(atof(argv[3])/PB_TS);
        for (int i = 0; i < 4; i++) x[i] = atof(argv[4+i]);
        pendubot_init(&s, (pendubot_kind)atoi(argv[2]));
        for (long k = 0; k <= n; k++) {
            row[0] = (double)k*PB_TS;
            memcpy(row + 1, x, sizeof x);
            row[5] = control(x, &s);
            row[6] = s.mode;
            fwrite(row, sizeof row[0], 7, out);
            double d = row[0] >= push_start && row[0] < push_end ? push_tau : 0;
            plant_step(x, row[5], d, PB_TS);
        }
        return fclose(out) != 0;
    }
    fprintf(stderr, "usage: pendubot_host replay in out | sim kind T q1 q2 q1dot q2dot out\n");
    return 2;
}
