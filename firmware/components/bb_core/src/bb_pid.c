#include "bb_pid.h"

#include <math.h>

float bb_clampf(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

void bb_pid_reset(bb_pid_t *pid)
{
    pid->i_term = 0.0f;
    pid->saturated = false;
}

float bb_pid_update(bb_pid_t *pid, const bb_pid_gains_t *g, float err_deg,
                    float rate_dps, float dt_s)
{
    float pd = g->kp * err_deg + g->kd * rate_dps;
    float raw = pd + pid->i_term;

    if (g->ki == 0.0f) {
        pid->i_term = 0.0f;
    } else if (fabsf(raw) < g->out_limit || raw * err_deg < 0.0f) {
        pid->i_term += g->ki * err_deg * dt_s;
    }
    pid->i_term = bb_clampf(pid->i_term, -g->i_limit, g->i_limit);

    float u = pd + pid->i_term;
    pid->saturated = fabsf(u) >= g->out_limit;
    return bb_clampf(u, -g->out_limit, g->out_limit);
}

float bb_deadband_compensate(float u, float deadband, float zero_window)
{
    float mag = fabsf(u);
    if (mag <= zero_window) {
        return 0.0f;
    }
    if (mag > 1.0f) {
        mag = 1.0f;
    }
    if (deadband > 0.0f) {
        mag = deadband + (1.0f - deadband) * mag;
    }
    return u < 0.0f ? -mag : mag;
}

void bb_motor_shape(float u, const bb_motor_shape_t *s, float *left, float *right)
{
    float d = bb_deadband_compensate(u, s->deadband, s->zero_window);
    d = bb_clampf(d, -s->out_limit, s->out_limit);
    *left = s->left_invert ? -d : d;
    *right = s->right_invert ? -d : d;
}
