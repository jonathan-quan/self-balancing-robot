/*
 * bb_pid.h - pitch PID with gyro-rate damping and anti-windup, plus the
 * motor output shaping (deadband compensation, direction, limits).
 *
 *   u = kp * err + I + kd * rate          (normalised duty, -1..+1)
 *   err  = pitch - trim   [deg]   (positive = leaning forward)
 *   rate = gyro pitch rate [deg/s], used directly: no differentiated error,
 *          so no derivative kick from trim or gain changes.
 * Positive u drives the wheels toward +Y, i.e. under a forward-leaning body.
 */
#ifndef BB_PID_H
#define BB_PID_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float kp;
    float ki;
    float kd;
    float out_limit;    /* |u| clamp, 0..1 */
    float i_limit;      /* |I-term| clamp, in output units */
} bb_pid_gains_t;

typedef struct {
    /* Stored as the I-term's contribution to u (already multiplied by ki),
     * so changing ki while running does not step the output. */
    float i_term;
    bool saturated;
} bb_pid_t;

void bb_pid_reset(bb_pid_t *pid);

/* Anti-windup: the I-term is clamped to +/-i_limit and integration is
 * suspended while the output is saturated and the error would drive it
 * further into saturation (conditional integration). */
float bb_pid_update(bb_pid_t *pid, const bb_pid_gains_t *g, float err_deg,
                    float rate_dps, float dt_s);

/* Maps |u| in (zero_window, 1] onto [deadband, 1] keeping the sign;
 * |u| <= zero_window gives exactly 0. deadband = 0 only applies the window. */
float bb_deadband_compensate(float u, float deadband, float zero_window);

typedef struct {
    float deadband;
    float zero_window;
    float out_limit;
    bool left_invert;
    bool right_invert;
} bb_motor_shape_t;

/* Converts one balance command into signed left/right duties, -1..+1. */
void bb_motor_shape(float u, const bb_motor_shape_t *s, float *left, float *right);

float bb_clampf(float v, float lo, float hi);

#ifdef __cplusplus
}
#endif
#endif /* BB_PID_H */
