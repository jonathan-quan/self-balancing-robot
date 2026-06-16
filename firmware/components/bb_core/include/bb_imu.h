/*
 * bb_imu.h - hardware-independent IMU maths: axis mapping, unit scaling,
 * stationary gyro calibration and the pitch complementary filter.
 *
 * Body frame (same as the CAD): +X right wheel / shaft axis, +Y front, +Z up.
 * Pitch is POSITIVE when the top of the robot leans toward +Y (forward).
 *   pitch_from_accel = atan2(-a_y, a_z)   (accelerometer reads +1 g on +Z upright)
 *   pitch_rate       = -(gyro_x)          (forward lean is a negative rotation about +X)
 */
#ifndef BB_IMU_H
#define BB_IMU_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    int16_t accel[3];   /* chip X, Y, Z, raw LSB */
    int16_t gyro[3];
    int16_t temp;
} bb_imu_raw_t;

/* body[i] = sign[i] * chip[axis[i]] */
typedef struct {
    uint8_t axis[3];
    int8_t sign[3];
} bb_axis_map_t;

typedef struct {
    float accel_g[3];   /* body X, Y, Z */
    float gyro_dps[3];
} bb_imu_body_t;

/* True only for a proper rotation: a permutation with +/-1 signs and
 * determinant +1 (the MPU6050 is right-handed, so a mirror is a typo). */
bool bb_axis_map_valid(const bb_axis_map_t *map);

void bb_imu_to_body(const bb_axis_map_t *map, float accel_lsb_per_g,
                    float gyro_lsb_per_dps, const bb_imu_raw_t *raw,
                    bb_imu_body_t *out);

float bb_accel_norm_g(const bb_imu_body_t *b);
float bb_pitch_from_accel_deg(const float accel_g[3]);
/* gyro_bias_dps may be NULL (treated as zero). */
float bb_pitch_rate_dps(const bb_imu_body_t *b, const float *gyro_bias_dps);

/* ---- stationary gyro calibration ---- */
typedef enum {
    BB_CAL_NONE = 0,        /* never run */
    BB_CAL_OK,
    BB_CAL_RUNNING,
    BB_CAL_ERR_MOVING,      /* gyro or accel spread too large */
    BB_CAL_ERR_ACCEL_NORM,  /* mean |a| not ~1 g: wrong scale or not at rest */
    BB_CAL_ERR_BIAS,        /* bias beyond plausible zero-rate offset */
    BB_CAL_ERR_IMU,         /* read failures during calibration */
    BB_CAL_ERR_ABORTED,
} bb_cal_result_t;

typedef struct {
    uint32_t target_samples;
    float gyro_max_spread_dps;
    float accel_max_spread_g;
    float accel_norm_tol_g;
    float max_bias_dps;
} bb_cal_limits_t;

typedef struct {
    uint32_t n;
    double gyro_sum[3];
    double accel_sum[3];
    float gyro_min[3], gyro_max[3];
    float accel_min[3], accel_max[3];
} bb_cal_t;

void bb_cal_begin(bb_cal_t *cal);
void bb_cal_add(bb_cal_t *cal, const bb_imu_body_t *sample);
/* On BB_CAL_OK writes the gyro bias and mean accel; otherwise leaves them. */
bb_cal_result_t bb_cal_finish(const bb_cal_t *cal, const bb_cal_limits_t *lim,
                              float gyro_bias_dps[3], float accel_mean_g[3]);
const char *bb_cal_result_name(bb_cal_result_t r);

/* ---- complementary filter ---- */
typedef struct {
    float pitch_deg;
    bool initialised;
} bb_cfilter_t;

void bb_cfilter_reset(bb_cfilter_t *f);
void bb_cfilter_set(bb_cfilter_t *f, float pitch_deg);
/* Integrates the gyro rate over dt_s and, when accel_trusted, pulls the
 * estimate toward the accelerometer angle with time constant tau_s. */
float bb_cfilter_update(bb_cfilter_t *f, float accel_pitch_deg, float rate_dps,
                        float dt_s, float tau_s, bool accel_trusted);

#ifdef __cplusplus
}
#endif
#endif /* BB_IMU_H */
