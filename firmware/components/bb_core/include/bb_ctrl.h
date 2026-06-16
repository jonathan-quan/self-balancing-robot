/*
 * bb_ctrl.h - the balance controller as a pure, hardware-independent state
 * machine. The firmware feeds it one IMU sample and a timestamp per control
 * tick and applies the motor command it returns; the host tests do the same
 * against scripted inputs and a simulated plant.
 *
 * States
 *   IDLE         not calibrated; motors off
 *   CALIBRATING  collecting stationary gyro samples; motors off
 *   READY        calibrated, sensor healthy; motors off, may be armed
 *   ARMED        balancing; the only state with closed-loop motor output
 *   MOTOR_TEST   timed open-loop pulse for direction checks
 *   FAULT        latched; motors off until `clear`, and never re-arms itself
 */
#ifndef BB_CTRL_H
#define BB_CTRL_H

#include <stdbool.h>
#include <stdint.h>

#include "bb_imu.h"
#include "bb_pid.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    BB_STATE_IDLE = 0,
    BB_STATE_CALIBRATING,
    BB_STATE_READY,
    BB_STATE_ARMED,
    BB_STATE_MOTOR_TEST,
    BB_STATE_FAULT,
} bb_state_t;

/* Latched fault bits. */
#define BB_FAULT_TILT           (1u << 0)   /* |pitch - trim| over limit while armed */
#define BB_FAULT_IMU_READ       (1u << 1)   /* consecutive failed reads */
#define BB_FAULT_IMU_STALE      (1u << 2)   /* last good sample too old, or frozen data */
#define BB_FAULT_IMU_RANGE      (1u << 3)   /* implausible accelerometer magnitude */
#define BB_FAULT_LOOP_TIMING    (1u << 4)   /* control period overrun / watchdog */
#define BB_FAULT_CONFIG         (1u << 5)   /* invalid static configuration */
#define BB_FAULT_IMU_ANY        (BB_FAULT_IMU_READ | BB_FAULT_IMU_STALE | BB_FAULT_IMU_RANGE)

/* Static configuration: fixed at boot from bb_config.h. */
typedef struct {
    bb_axis_map_t axis_map;
    float accel_lsb_per_g;
    float gyro_lsb_per_dps;
    uint32_t loop_period_us;
    bool motors_configured;         /* pins assigned AND output enabled */

    uint32_t overrun_us;
    uint32_t overrun_max_consec;
    uint32_t hard_limit_us;

    float accel_trust_min_g;
    float accel_trust_max_g;
    bb_cal_limits_t cal;

    uint32_t imu_max_consec_fail;
    uint32_t imu_stale_us;
    uint32_t imu_frozen_samples;
    float imu_range_min_g;
    float imu_range_max_g;
    uint32_t imu_range_samples;

    float deadband_zero_window;
    float test_max_duty;
    uint32_t test_max_ms;
} bb_ctrl_config_t;

/* Runtime-tunable parameters (`set <name> <value>`). */
typedef struct {
    float kp, ki, kd;
    float trim_deg;
    float out_limit;
    float i_limit;
    float deadband;
    float tilt_limit_deg;
    float arm_window_deg;
    float filter_tau_s;
    bool left_invert;
    bool right_invert;
} bb_params_t;

typedef enum {
    BB_OK = 0,
    BB_ERR_UNKNOWN_PARAM,
    BB_ERR_RANGE,
    BB_ERR_ONLY_WHEN_DISARMED,
    BB_ERR_NOT_CALIBRATED,
    BB_ERR_FAULT_LATCHED,
    BB_ERR_MOTORS_NOT_CONFIGURED,
    BB_ERR_IMU_INVALID,
    BB_ERR_TILT_WINDOW,
    BB_ERR_BUSY,
    BB_ERR_NO_FAULT,
    BB_ERR_CONFIG,
} bb_err_t;

const char *bb_err_name(bb_err_t e);
const char *bb_state_name(bb_state_t s);
/* Writes e.g. "TILT|IMU_READ" (or "none") into buf. */
void bb_fault_names(uint32_t faults, char *buf, unsigned buf_len);

typedef struct {
    const char *name;
    const char *help;
    float min, max;
    bool live;      /* may be changed while armed */
} bb_param_info_t;

unsigned bb_param_count(void);
const bb_param_info_t *bb_param_info(unsigned index);

typedef enum { BB_SIDE_LEFT, BB_SIDE_RIGHT, BB_SIDE_BOTH } bb_side_t;

/* One control tick's inputs. */
typedef struct {
    int64_t now_us;
    bool imu_read_ok;
    bb_imu_raw_t raw;           /* valid when imu_read_ok */
    bool watchdog_tripped;      /* external loop watchdog fired since last tick */
} bb_step_in_t;

/* What the motor driver must do until the next tick. */
typedef struct {
    bool enable;                /* false: STBY low, all outputs off */
    float left;                 /* signed duty, -1..+1 */
    float right;
} bb_motor_cmd_t;

typedef struct {
    bb_ctrl_config_t cfg;
    bb_params_t params;
    bb_state_t state;
    uint32_t faults;
    bool calibrated;
    bb_cal_result_t cal_result;
    bb_cal_t cal;
    float gyro_bias_dps[3];

    bb_cfilter_t filter;
    bb_pid_t pid;

    /* timing */
    bool have_last_tick;
    int64_t last_tick_us;
    uint32_t dt_us;
    uint32_t dt_max_us;
    uint32_t overrun_count;
    uint32_t overrun_consec;

    /* IMU health */
    bool have_sample;
    int64_t last_good_us;
    bb_imu_raw_t last_raw;
    uint32_t fail_consec;
    uint32_t fail_total;
    uint32_t frozen_count;
    uint32_t range_count;

    /* latest estimates / outputs */
    bb_imu_body_t body;
    float accel_pitch_deg;
    float pitch_deg;
    float rate_dps;
    float u;
    bb_motor_cmd_t out;

    /* motor test */
    bb_state_t test_return_state;
    int64_t test_end_us;
    float test_left, test_right;
} bb_ctrl_t;

void bb_ctrl_init(bb_ctrl_t *c, const bb_ctrl_config_t *cfg, const bb_params_t *params);

/* Runs one control tick. Always writes *out; motors are enabled only in
 * ARMED and MOTOR_TEST. */
void bb_ctrl_step(bb_ctrl_t *c, const bb_step_in_t *in, bb_motor_cmd_t *out);

/* Commands. None of them can leave a latched fault except bb_ctrl_clear(),
 * and nothing arms except an explicit bb_ctrl_arm(). */
bb_err_t bb_ctrl_start_calibration(bb_ctrl_t *c);
bb_err_t bb_ctrl_arm(bb_ctrl_t *c);
void bb_ctrl_stop(bb_ctrl_t *c);            /* disarm / abort test / abort cal */
bb_err_t bb_ctrl_clear(bb_ctrl_t *c);
bb_err_t bb_ctrl_zero_trim(bb_ctrl_t *c);   /* trim := current pitch, disarmed only */
bb_err_t bb_ctrl_motor_test(bb_ctrl_t *c, bb_side_t side, float duty,
                            uint32_t duration_ms, int64_t now_us);
bb_err_t bb_ctrl_set_param(bb_ctrl_t *c, const char *name, float value);
bool bb_ctrl_get_param(const bb_ctrl_t *c, const char *name, float *value);

/* Call after the caller deliberately blocked the loop while the motors were
 * off (e.g. re-initialising the sensor) so the gap is not counted as an
 * overrun. Ignored while motors are active. */
void bb_ctrl_resync_timing(bb_ctrl_t *c);

bool bb_ctrl_imu_healthy(const bb_ctrl_t *c);
bool bb_ctrl_motors_active(const bb_ctrl_t *c);

#ifdef __cplusplus
}
#endif
#endif /* BB_CTRL_H */
