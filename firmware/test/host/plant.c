#include "plant.h"

#include <math.h>

/* Nominal mass model from results.json ("nominal"), derived from the v3 CAD
 * with ASSUMED component masses (not weighed). */
#define MB      0.4405353143021028      /* body mass excluding wheels [kg] */
#define MTOTAL  0.4705353143021028
#define LEN     0.10853335121733533     /* axle to body centre of mass [m] */
#define OFFSET  (-0.055702856425078245) /* COM angle from chassis +Z [rad] */
#define INERTIA 0.0016555196157448655   /* body, about its COM [kg m^2] */
#define IW      9.43697612539711e-06    /* both wheels [kg m^2] */
#define R       0.025                   /* wheel radius [m] */
#define G       9.80665
#define DAMP    0.015

/* Adafruit #3777 vendor data: 0.8 kgf cm stall and 250 rpm no-load at 6 V. */
#define STALL6  (0.8 * 0.0980665)
#define KTV     (2.0 * STALL6 / 6.0)                /* pair torque per volt */
#define KE      (6.0 / (250.0 * 2.0 * M_PI / 60.0)) /* volts per rad/s */

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

double plant_balance_pitch_deg(void)
{
    return -OFFSET * 180.0 / M_PI;
}

double plant_chassis_pitch_deg(const plant_state_t *s)
{
    return (s->theta - OFFSET) * 180.0 / M_PI;
}

void plant_default_params(plant_params_t *p)
{
    p->lag_s = 0.020;
    p->supply_v = 5.0;
    p->torque_fraction = 0.5;
    p->dead_v = 0.0;
}

static void accel(double theta, double w, double tau, double v, double *av, double *aw)
{
    double a = MTOTAL + IW / (R * R);
    double b = MB * LEN;
    double c = INERTIA + MB * LEN * LEN;
    double h = b * cos(theta);
    double det = a * c - h * h;
    double f = tau / R + b * sin(theta) * w * w - DAMP * v;
    double q = b * G * sin(theta) - tau;
    *av = (c * f - h * q) / det;
    *aw = (a * q - h * f) / det;
}

static void deriv(const double s[5], const plant_params_t *p, double volts, double d[5])
{
    double cap = 2.0 * STALL6 * p->supply_v / 6.0 * p->torque_fraction;
    double omega = s[1] / R - s[3];
    double target = KTV * (volts - KE * omega);
    if (target > cap) target = cap;
    if (target < -cap) target = -cap;
    double av, aw;
    accel(s[2], s[3], s[4], s[1], &av, &aw);
    d[0] = s[1];
    d[1] = av;
    d[2] = s[3];
    d[3] = aw;
    d[4] = (target - s[4]) / p->lag_s;
}

void plant_step(plant_state_t *st, const plant_params_t *p, double duty, double dt,
                double *x_acc, double *w_acc)
{
    double s[5] = { st->x, st->v, st->theta, st->w, st->tau };
    double volts = duty * p->supply_v;
    double mag = fabs(volts) - p->dead_v;
    volts = mag > 0.0 ? copysign(mag, volts) : 0.0;

    if (x_acc && w_acc) {
        accel(s[2], s[3], s[4], s[1], x_acc, w_acc);
    }
    double k1[5], k2[5], k3[5], k4[5], t[5];
    deriv(s, p, volts, k1);
    for (int i = 0; i < 5; i++) t[i] = s[i] + dt * k1[i] / 2.0;
    deriv(t, p, volts, k2);
    for (int i = 0; i < 5; i++) t[i] = s[i] + dt * k2[i] / 2.0;
    deriv(t, p, volts, k3);
    for (int i = 0; i < 5; i++) t[i] = s[i] + dt * k3[i];
    deriv(t, p, volts, k4);
    for (int i = 0; i < 5; i++) {
        s[i] += dt / 6.0 * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]);
    }
    st->x = s[0];
    st->v = s[1];
    st->theta = s[2];
    st->w = s[3];
    st->tau = s[4];
}
