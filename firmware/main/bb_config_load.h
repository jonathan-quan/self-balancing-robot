/*
 * bb_config_load.h - turns the bb_config.h macros into the structures the
 * control core consumes. Shared by the firmware and the host tests so both
 * exercise the same configuration.
 */
#ifndef BB_CONFIG_LOAD_H
#define BB_CONFIG_LOAD_H

#include "bb_config.h"
#include "bb_ctrl.h"

static inline bb_ctrl_config_t bb_config_load(void)
{
    bb_ctrl_config_t c = {
        .axis_map = {
            .axis = { BB_CFG_IMU_BODY_X_AXIS, BB_CFG_IMU_BODY_Y_AXIS, BB_CFG_IMU_BODY_Z_AXIS },
            .sign = { BB_CFG_IMU_BODY_X_SIGN, BB_CFG_IMU_BODY_Y_SIGN, BB_CFG_IMU_BODY_Z_SIGN },
        },
        .accel_lsb_per_g = BB_CFG_MPU_ACCEL_LSB_PER_G,
        .gyro_lsb_per_dps = BB_CFG_MPU_GYRO_LSB_PER_DPS,
        .loop_period_us = 1000000u / BB_CFG_LOOP_HZ,
        .motors_configured = BB_CFG_MOTORS_CONFIGURED ? true : false,
        .overrun_us = BB_CFG_LOOP_OVERRUN_US,
        .overrun_max_consec = BB_CFG_LOOP_OVERRUN_MAX_CONSEC,
        .hard_limit_us = BB_CFG_LOOP_HARD_LIMIT_US,
        .accel_trust_min_g = BB_CFG_ACCEL_TRUST_MIN_G,
        .accel_trust_max_g = BB_CFG_ACCEL_TRUST_MAX_G,
        .cal = {
            .target_samples = BB_CFG_CAL_SAMPLES,
            .gyro_max_spread_dps = BB_CFG_CAL_GYRO_MAX_SPREAD_DPS,
            .accel_max_spread_g = BB_CFG_CAL_ACCEL_MAX_SPREAD_G,
            .accel_norm_tol_g = BB_CFG_CAL_ACCEL_NORM_TOL_G,
            .max_bias_dps = BB_CFG_CAL_MAX_BIAS_DPS,
        },
        .imu_max_consec_fail = BB_CFG_IMU_MAX_CONSEC_FAIL,
        .imu_stale_us = BB_CFG_IMU_STALE_US,
        .imu_frozen_samples = BB_CFG_IMU_FROZEN_SAMPLES,
        .imu_range_min_g = BB_CFG_IMU_RANGE_MIN_G,
        .imu_range_max_g = BB_CFG_IMU_RANGE_MAX_G,
        .imu_range_samples = BB_CFG_IMU_RANGE_SAMPLES,
        .deadband_zero_window = BB_CFG_DEADBAND_ZERO_WINDOW,
        .test_max_duty = BB_CFG_TEST_MAX_DUTY,
        .test_max_ms = BB_CFG_TEST_MAX_MS,
    };
    return c;
}

static inline bb_params_t bb_params_load(void)
{
    bb_params_t p = {
        .kp = BB_CFG_KP,
        .ki = BB_CFG_KI,
        .kd = BB_CFG_KD,
        .trim_deg = BB_CFG_TRIM_DEG,
        .out_limit = BB_CFG_OUTPUT_LIMIT,
        .i_limit = BB_CFG_INTEGRAL_LIMIT,
        .deadband = BB_CFG_DEADBAND,
        .tilt_limit_deg = BB_CFG_TILT_LIMIT_DEG,
        .arm_window_deg = BB_CFG_ARM_WINDOW_DEG,
        .filter_tau_s = BB_CFG_FILTER_TAU_S,
        .left_invert = BB_CFG_MOTOR_LEFT_INVERT ? true : false,
        .right_invert = BB_CFG_MOTOR_RIGHT_INVERT ? true : false,
    };
    return p;
}

#endif /* BB_CONFIG_LOAD_H */
