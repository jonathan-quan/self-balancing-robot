#include "bb_imu.h"

#include <math.h>
#include <string.h>

#define BB_RAD_TO_DEG 57.29577951308232f

bool bb_axis_map_valid(const bb_axis_map_t *map)
{
    bool seen[3] = { false, false, false };
    for (int i = 0; i < 3; i++) {
        if (map->axis[i] > 2 || seen[map->axis[i]]) {
            return false;
        }
        seen[map->axis[i]] = true;
        if (map->sign[i] != 1 && map->sign[i] != -1) {
            return false;
        }
    }
    /* Determinant of a signed permutation matrix:
     * parity of the permutation times the product of the signs. */
    int a = map->axis[0], b = map->axis[1], c = map->axis[2];
    bool even = (a == 0 && b == 1 && c == 2) || (a == 1 && b == 2 && c == 0) ||
                (a == 2 && b == 0 && c == 1);
    int det = (even ? 1 : -1) * map->sign[0] * map->sign[1] * map->sign[2];
    return det == 1;
}

void bb_imu_to_body(const bb_axis_map_t *map, float accel_lsb_per_g,
                    float gyro_lsb_per_dps, const bb_imu_raw_t *raw,
                    bb_imu_body_t *out)
{
    for (int i = 0; i < 3; i++) {
        float s = (float)map->sign[i];
        out->accel_g[i] = s * (float)raw->accel[map->axis[i]] / accel_lsb_per_g;
        out->gyro_dps[i] = s * (float)raw->gyro[map->axis[i]] / gyro_lsb_per_dps;
    }
}

float bb_accel_norm_g(const bb_imu_body_t *b)
{
    return sqrtf(b->accel_g[0] * b->accel_g[0] + b->accel_g[1] * b->accel_g[1] +
                 b->accel_g[2] * b->accel_g[2]);
}

float bb_pitch_from_accel_deg(const float accel_g[3])
{
    return atan2f(-accel_g[1], accel_g[2]) * BB_RAD_TO_DEG;
}

float bb_pitch_rate_dps(const bb_imu_body_t *b, const float *gyro_bias_dps)
{
    float bias = gyro_bias_dps ? gyro_bias_dps[0] : 0.0f;
    return -(b->gyro_dps[0] - bias);
}

void bb_cal_begin(bb_cal_t *cal)
{
    memset(cal, 0, sizeof(*cal));
}

void bb_cal_add(bb_cal_t *cal, const bb_imu_body_t *s)
{
    for (int i = 0; i < 3; i++) {
        float g = s->gyro_dps[i], a = s->accel_g[i];
        cal->gyro_sum[i] += g;
        cal->accel_sum[i] += a;
        if (cal->n == 0) {
            cal->gyro_min[i] = cal->gyro_max[i] = g;
            cal->accel_min[i] = cal->accel_max[i] = a;
        } else {
            if (g < cal->gyro_min[i]) cal->gyro_min[i] = g;
            if (g > cal->gyro_max[i]) cal->gyro_max[i] = g;
            if (a < cal->accel_min[i]) cal->accel_min[i] = a;
            if (a > cal->accel_max[i]) cal->accel_max[i] = a;
        }
    }
    cal->n++;
}

bb_cal_result_t bb_cal_finish(const bb_cal_t *cal, const bb_cal_limits_t *lim,
                              float gyro_bias_dps[3], float accel_mean_g[3])
{
    if (cal->n == 0) {
        return BB_CAL_ERR_IMU;
    }
    float bias[3], mean[3];
    for (int i = 0; i < 3; i++) {
        if (cal->gyro_max[i] - cal->gyro_min[i] > lim->gyro_max_spread_dps ||
            cal->accel_max[i] - cal->accel_min[i] > lim->accel_max_spread_g) {
            return BB_CAL_ERR_MOVING;
        }
        bias[i] = (float)(cal->gyro_sum[i] / cal->n);
        mean[i] = (float)(cal->accel_sum[i] / cal->n);
    }
    float norm = sqrtf(mean[0] * mean[0] + mean[1] * mean[1] + mean[2] * mean[2]);
    if (fabsf(norm - 1.0f) > lim->accel_norm_tol_g) {
        return BB_CAL_ERR_ACCEL_NORM;
    }
    for (int i = 0; i < 3; i++) {
        if (fabsf(bias[i]) > lim->max_bias_dps) {
            return BB_CAL_ERR_BIAS;
        }
    }
    for (int i = 0; i < 3; i++) {
        gyro_bias_dps[i] = bias[i];
        accel_mean_g[i] = mean[i];
    }
    return BB_CAL_OK;
}

const char *bb_cal_result_name(bb_cal_result_t r)
{
    switch (r) {
    case BB_CAL_NONE: return "none";
    case BB_CAL_OK: return "ok";
    case BB_CAL_RUNNING: return "running";
    case BB_CAL_ERR_MOVING: return "failed:moving";
    case BB_CAL_ERR_ACCEL_NORM: return "failed:accel_norm";
    case BB_CAL_ERR_BIAS: return "failed:bias_too_large";
    case BB_CAL_ERR_IMU: return "failed:imu_read";
    case BB_CAL_ERR_ABORTED: return "failed:aborted";
    }
    return "?";
}

void bb_cfilter_reset(bb_cfilter_t *f)
{
    f->pitch_deg = 0.0f;
    f->initialised = false;
}

void bb_cfilter_set(bb_cfilter_t *f, float pitch_deg)
{
    f->pitch_deg = pitch_deg;
    f->initialised = true;
}

float bb_cfilter_update(bb_cfilter_t *f, float accel_pitch_deg, float rate_dps,
                        float dt_s, float tau_s, bool accel_trusted)
{
    if (!f->initialised) {
        /* Never start from a wild accelerometer reading. */
        if (accel_trusted) {
            bb_cfilter_set(f, accel_pitch_deg);
        }
        return f->pitch_deg;
    }
    float predicted = f->pitch_deg + rate_dps * dt_s;
    if (accel_trusted && tau_s > 0.0f) {
        float alpha = tau_s / (tau_s + dt_s);
        /* Shortest angular distance, so +/-180 wrap cannot yank the estimate. */
        float err = accel_pitch_deg - predicted;
        while (err > 180.0f) err -= 360.0f;
        while (err < -180.0f) err += 360.0f;
        predicted += (1.0f - alpha) * err;
    }
    while (predicted > 180.0f) predicted -= 360.0f;
    while (predicted < -180.0f) predicted += 360.0f;
    f->pitch_deg = predicted;
    return f->pitch_deg;
}
