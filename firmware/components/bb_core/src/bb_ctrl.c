#include "bb_ctrl.h"

#include <math.h>
#include <string.h>

/* ------------------------------------------------------------------ names */

const char *bb_state_name(bb_state_t s)
{
    switch (s) {
    case BB_STATE_IDLE: return "IDLE";
    case BB_STATE_CALIBRATING: return "CALIBRATING";
    case BB_STATE_READY: return "READY";
    case BB_STATE_ARMED: return "ARMED";
    case BB_STATE_MOTOR_TEST: return "MOTOR_TEST";
    case BB_STATE_FAULT: return "FAULT";
    }
    return "?";
}

const char *bb_err_name(bb_err_t e)
{
    switch (e) {
    case BB_OK: return "ok";
    case BB_ERR_UNKNOWN_PARAM: return "unknown parameter";
    case BB_ERR_RANGE: return "value out of range";
    case BB_ERR_ONLY_WHEN_DISARMED: return "only allowed while motors are off";
    case BB_ERR_NOT_CALIBRATED: return "not calibrated (run `cal`)";
    case BB_ERR_FAULT_LATCHED: return "fault latched (inspect `status`, then `clear`)";
    case BB_ERR_MOTORS_NOT_CONFIGURED:
        return "motor outputs not configured (bb_config.h: pins + BB_CFG_MOTOR_OUTPUT_ENABLE)";
    case BB_ERR_IMU_INVALID: return "IMU readings not valid";
    case BB_ERR_TILT_WINDOW: return "pitch too far from trim to arm";
    case BB_ERR_BUSY: return "busy (stop first)";
    case BB_ERR_NO_FAULT: return "no fault to clear";
    case BB_ERR_CONFIG: return "invalid configuration (fix bb_config.h and reflash)";
    }
    return "?";
}

void bb_fault_names(uint32_t faults, char *buf, unsigned buf_len)
{
    static const struct { uint32_t bit; const char *name; } table[] = {
        { BB_FAULT_TILT, "TILT" },
        { BB_FAULT_IMU_READ, "IMU_READ" },
        { BB_FAULT_IMU_STALE, "IMU_STALE" },
        { BB_FAULT_IMU_RANGE, "IMU_RANGE" },
        { BB_FAULT_LOOP_TIMING, "LOOP_TIMING" },
        { BB_FAULT_CONFIG, "CONFIG" },
    };
    unsigned pos = 0;
    if (buf_len == 0) {
        return;
    }
    buf[0] = '\0';
    for (unsigned i = 0; i < sizeof(table) / sizeof(table[0]); i++) {
        if (!(faults & table[i].bit)) {
            continue;
        }
        const char *n = table[i].name;
        if (pos && pos + 1 < buf_len) {
            buf[pos++] = '|';
        }
        while (*n && pos + 1 < buf_len) {
            buf[pos++] = *n++;
        }
        buf[pos] = '\0';
    }
    if (pos == 0) {
        strncpy(buf, "none", buf_len - 1);
        buf[buf_len - 1] = '\0';
    }
}

/* ------------------------------------------------------------- parameters */

enum {
    P_KP, P_KI, P_KD, P_TRIM, P_OUTLIM, P_ILIM, P_DEADBAND, P_TILTLIM,
    P_ARMWIN, P_TAU, P_LINV, P_RINV, P_COUNT
};

static const bb_param_info_t s_params[P_COUNT] = {
    [P_KP]       = { "kp", "proportional gain [duty/deg]", 0.0f, 5.0f, true },
    [P_KI]       = { "ki", "integral gain [duty/(deg*s)]", 0.0f, 20.0f, true },
    [P_KD]       = { "kd", "gyro-rate damping gain [duty/(deg/s)]", 0.0f, 1.0f, true },
    [P_TRIM]     = { "trim", "balance-point pitch [deg]", -20.0f, 20.0f, true },
    [P_OUTLIM]   = { "outlim", "max |motor command| [0..1]", 0.0f, 1.0f, true },
    [P_ILIM]     = { "ilim", "max |integral term| [0..1]", 0.0f, 1.0f, true },
    [P_DEADBAND] = { "deadband", "motor deadband compensation duty, 0 = off", 0.0f, 0.5f, true },
    [P_TILTLIM]  = { "tiltlim", "tilt fault threshold from trim [deg]", 5.0f, 45.0f, false },
    [P_ARMWIN]   = { "armwin", "max |pitch - trim| to allow arming [deg]", 0.5f, 15.0f, false },
    [P_TAU]      = { "tau", "complementary filter time constant [s]", 0.05f, 5.0f, true },
    [P_LINV]     = { "linv", "invert left motor direction (0/1)", 0.0f, 1.0f, false },
    [P_RINV]     = { "rinv", "invert right motor direction (0/1)", 0.0f, 1.0f, false },
};

unsigned bb_param_count(void)
{
    return P_COUNT;
}

const bb_param_info_t *bb_param_info(unsigned index)
{
    return index < P_COUNT ? &s_params[index] : NULL;
}

static int param_index(const char *name)
{
    for (int i = 0; i < P_COUNT; i++) {
        if (strcmp(name, s_params[i].name) == 0) {
            return i;
        }
    }
    return -1;
}

static float *param_float(bb_params_t *p, int idx)
{
    switch (idx) {
    case P_KP: return &p->kp;
    case P_KI: return &p->ki;
    case P_KD: return &p->kd;
    case P_TRIM: return &p->trim_deg;
    case P_OUTLIM: return &p->out_limit;
    case P_ILIM: return &p->i_limit;
    case P_DEADBAND: return &p->deadband;
    case P_TILTLIM: return &p->tilt_limit_deg;
    case P_ARMWIN: return &p->arm_window_deg;
    case P_TAU: return &p->filter_tau_s;
    default: return NULL;
    }
}

bool bb_ctrl_motors_active(const bb_ctrl_t *c)
{
    return c->state == BB_STATE_ARMED || c->state == BB_STATE_MOTOR_TEST;
}

bb_err_t bb_ctrl_set_param(bb_ctrl_t *c, const char *name, float value)
{
    int idx = param_index(name);
    if (idx < 0) {
        return BB_ERR_UNKNOWN_PARAM;
    }
    const bb_param_info_t *info = &s_params[idx];
    /* Written so that NaN fails the test. */
    if (!(value >= info->min && value <= info->max)) {
        return BB_ERR_RANGE;
    }
    if (!info->live && bb_ctrl_motors_active(c)) {
        return BB_ERR_ONLY_WHEN_DISARMED;
    }
    if (idx == P_LINV || idx == P_RINV) {
        if (value != 0.0f && value != 1.0f) {
            return BB_ERR_RANGE;
        }
        if (idx == P_LINV) {
            c->params.left_invert = value != 0.0f;
        } else {
            c->params.right_invert = value != 0.0f;
        }
        return BB_OK;
    }
    *param_float(&c->params, idx) = value;
    return BB_OK;
}

bool bb_ctrl_get_param(const bb_ctrl_t *c, const char *name, float *value)
{
    int idx = param_index(name);
    if (idx < 0) {
        return false;
    }
    if (idx == P_LINV) {
        *value = c->params.left_invert ? 1.0f : 0.0f;
    } else if (idx == P_RINV) {
        *value = c->params.right_invert ? 1.0f : 0.0f;
    } else {
        *value = *param_float((bb_params_t *)&c->params, idx);
    }
    return true;
}

static bool params_valid(const bb_params_t *p)
{
    bb_params_t copy = *p;
    for (int i = 0; i < P_COUNT; i++) {
        const float *v = param_float(&copy, i);
        if (v && !(*v >= s_params[i].min && *v <= s_params[i].max)) {
            return false;
        }
    }
    return true;
}

/* ------------------------------------------------------------------- init */

static void reset_imu_health(bb_ctrl_t *c)
{
    c->have_sample = false;
    c->fail_consec = 0;
    c->frozen_count = 0;
    c->range_count = 0;
}

static void motors_off(bb_ctrl_t *c)
{
    c->out.enable = false;
    c->out.left = 0.0f;
    c->out.right = 0.0f;
    c->u = 0.0f;
}

void bb_ctrl_init(bb_ctrl_t *c, const bb_ctrl_config_t *cfg, const bb_params_t *params)
{
    memset(c, 0, sizeof(*c));
    c->cfg = *cfg;
    c->params = *params;
    c->state = BB_STATE_IDLE;
    c->cal_result = BB_CAL_NONE;
    c->dt_us = cfg->loop_period_us;
    bb_cfilter_reset(&c->filter);
    bb_pid_reset(&c->pid);

    bool ok = bb_axis_map_valid(&cfg->axis_map) && cfg->accel_lsb_per_g > 0.0f &&
              cfg->gyro_lsb_per_dps > 0.0f && cfg->loop_period_us > 0 &&
              cfg->overrun_us > cfg->loop_period_us &&
              cfg->hard_limit_us >= cfg->overrun_us && cfg->cal.target_samples > 0 &&
              cfg->imu_max_consec_fail > 0 && cfg->imu_frozen_samples > 1 &&
              cfg->imu_range_samples > 0 && cfg->test_max_duty > 0.0f &&
              cfg->test_max_duty <= 1.0f && params_valid(params);
    if (!ok) {
        c->faults = BB_FAULT_CONFIG;
        c->state = BB_STATE_FAULT;
    }
}

/* ------------------------------------------------------------------- step */

static bool raw_equal(const bb_imu_raw_t *a, const bb_imu_raw_t *b)
{
    for (int i = 0; i < 3; i++) {
        if (a->accel[i] != b->accel[i] || a->gyro[i] != b->gyro[i]) {
            return false;
        }
    }
    return a->temp == b->temp;
}

static uint32_t imu_fault_bits(const bb_ctrl_t *c, int64_t now_us)
{
    uint32_t bits = 0;
    if (c->fail_consec >= c->cfg.imu_max_consec_fail) {
        bits |= BB_FAULT_IMU_READ;
    }
    if (c->have_sample && now_us - c->last_good_us > (int64_t)c->cfg.imu_stale_us) {
        bits |= BB_FAULT_IMU_STALE;
    }
    if (c->frozen_count >= c->cfg.imu_frozen_samples) {
        bits |= BB_FAULT_IMU_STALE;
    }
    if (c->range_count >= c->cfg.imu_range_samples) {
        bits |= BB_FAULT_IMU_RANGE;
    }
    return bits;
}

bool bb_ctrl_imu_healthy(const bb_ctrl_t *c)
{
    return c->have_sample && c->fail_consec == 0 && c->range_count == 0 &&
           c->frozen_count < c->cfg.imu_frozen_samples;
}

static void enter_fault(bb_ctrl_t *c, uint32_t bits)
{
    c->faults |= bits;
    c->state = BB_STATE_FAULT;
    bb_pid_reset(&c->pid);
    motors_off(c);
    if (bits & BB_FAULT_IMU_ANY) {
        /* The sensor may have reset (default ranges, sleep mode): its
         * configuration and bias can no longer be trusted. */
        c->calibrated = false;
    }
}

void bb_ctrl_step(bb_ctrl_t *c, const bb_step_in_t *in, bb_motor_cmd_t *out)
{
    const bb_ctrl_config_t *cfg = &c->cfg;

    /* ---- measured loop timing ---- */
    if (c->have_last_tick) {
        int64_t d = in->now_us - c->last_tick_us;
        if (d < 0) d = 0;
        if (d > (int64_t)UINT32_MAX) d = UINT32_MAX;
        c->dt_us = (uint32_t)d;
    } else {
        c->dt_us = cfg->loop_period_us;
        c->have_last_tick = true;
    }
    c->last_tick_us = in->now_us;
    if (c->dt_us > c->dt_max_us) {
        c->dt_max_us = c->dt_us;
    }
    if (c->dt_us > cfg->overrun_us) {
        c->overrun_count++;
        c->overrun_consec++;
    } else {
        c->overrun_consec = 0;
    }
    bool timing_fault = c->overrun_consec >= cfg->overrun_max_consec ||
                        c->dt_us > cfg->hard_limit_us || in->watchdog_tripped;

    /* ---- IMU sample, health and pitch estimate ---- */
    if (in->imu_read_ok) {
        c->fail_consec = 0;
        if (c->have_sample && raw_equal(&in->raw, &c->last_raw)) {
            c->frozen_count++;
        } else {
            c->frozen_count = 0;
        }
        c->last_raw = in->raw;
        bb_imu_to_body(&cfg->axis_map, cfg->accel_lsb_per_g, cfg->gyro_lsb_per_dps,
                       &in->raw, &c->body);
        float norm = bb_accel_norm_g(&c->body);
        if (norm < cfg->imu_range_min_g || norm > cfg->imu_range_max_g) {
            c->range_count++;
        } else {
            c->range_count = 0;
        }
        c->have_sample = true;
        c->last_good_us = in->now_us;

        c->rate_dps = bb_pitch_rate_dps(&c->body, c->calibrated ? c->gyro_bias_dps : NULL);
        c->accel_pitch_deg = bb_pitch_from_accel_deg(c->body.accel_g);
        /* Use the measured period, bounded so one bad timestamp cannot
         * inject a huge integration step. */
        float dt_us = bb_clampf((float)c->dt_us, 0.5f * cfg->loop_period_us,
                                4.0f * cfg->loop_period_us);
        bool trusted = norm >= cfg->accel_trust_min_g && norm <= cfg->accel_trust_max_g;
        c->pitch_deg = bb_cfilter_update(&c->filter, c->accel_pitch_deg, c->rate_dps,
                                         dt_us * 1e-6f, c->params.filter_tau_s, trusted);
    } else {
        c->fail_consec++;
        c->fail_total++;
    }
    uint32_t imu_bits = imu_fault_bits(c, in->now_us);

    /* ---- state machine ---- */
    switch (c->state) {
    case BB_STATE_IDLE:
    case BB_STATE_FAULT:
        break;

    case BB_STATE_CALIBRATING:
        if (imu_bits) {
            c->cal_result = BB_CAL_ERR_IMU;
            c->state = BB_STATE_IDLE;
        } else if (in->imu_read_ok) {
            bb_cal_add(&c->cal, &c->body);
            if (c->cal.n >= cfg->cal.target_samples) {
                float mean[3];
                c->cal_result = bb_cal_finish(&c->cal, &cfg->cal, c->gyro_bias_dps, mean);
                if (c->cal_result == BB_CAL_OK) {
                    c->calibrated = true;
                    bb_cfilter_set(&c->filter, bb_pitch_from_accel_deg(mean));
                    c->pitch_deg = c->filter.pitch_deg;
                    c->state = BB_STATE_READY;
                } else {
                    c->state = BB_STATE_IDLE;
                }
            }
        }
        break;

    case BB_STATE_READY:
        if (imu_bits) {
            enter_fault(c, imu_bits);
        }
        break;

    case BB_STATE_ARMED: {
        uint32_t bits = imu_bits;
        if (timing_fault) {
            bits |= BB_FAULT_LOOP_TIMING;
        }
        float err = c->pitch_deg - c->params.trim_deg;
        if (fabsf(err) > c->params.tilt_limit_deg) {
            bits |= BB_FAULT_TILT;
        }
        if (bits) {
            enter_fault(c, bits);
        } else if (in->imu_read_ok) {
            bb_pid_gains_t g = {
                .kp = c->params.kp, .ki = c->params.ki, .kd = c->params.kd,
                .out_limit = c->params.out_limit, .i_limit = c->params.i_limit,
            };
            bb_motor_shape_t shape = {
                .deadband = c->params.deadband,
                .zero_window = cfg->deadband_zero_window,
                .out_limit = c->params.out_limit,
                .left_invert = c->params.left_invert,
                .right_invert = c->params.right_invert,
            };
            float dt_us = bb_clampf((float)c->dt_us, 0.5f * cfg->loop_period_us,
                                    4.0f * cfg->loop_period_us);
            c->u = bb_pid_update(&c->pid, &g, err, c->rate_dps, dt_us * 1e-6f);
            bb_motor_shape(c->u, &shape, &c->out.left, &c->out.right);
            c->out.enable = true;
        }
        /* A single missed sample below the fault threshold holds the
         * previous command for one period. */
        break;
    }

    case BB_STATE_MOTOR_TEST:
        if (timing_fault) {
            enter_fault(c, BB_FAULT_LOOP_TIMING);
        } else if (in->now_us >= c->test_end_us) {
            c->state = c->test_return_state;
        } else {
            c->out.enable = true;
            c->out.left = c->test_left;
            c->out.right = c->test_right;
        }
        break;
    }

    if (!bb_ctrl_motors_active(c)) {
        motors_off(c);
    }
    *out = c->out;
}

/* --------------------------------------------------------------- commands */

bb_err_t bb_ctrl_start_calibration(bb_ctrl_t *c)
{
    if (c->faults & BB_FAULT_CONFIG) {
        return BB_ERR_CONFIG;
    }
    if (c->state == BB_STATE_FAULT) {
        return BB_ERR_FAULT_LATCHED;
    }
    if (c->state != BB_STATE_IDLE && c->state != BB_STATE_READY) {
        return BB_ERR_BUSY;
    }
    c->calibrated = false;
    reset_imu_health(c);
    bb_cal_begin(&c->cal);
    c->cal_result = BB_CAL_RUNNING;
    c->state = BB_STATE_CALIBRATING;
    return BB_OK;
}

void bb_ctrl_resync_timing(bb_ctrl_t *c)
{
    if (!bb_ctrl_motors_active(c)) {
        c->have_last_tick = false;
        c->overrun_consec = 0;
    }
}

bb_err_t bb_ctrl_arm(bb_ctrl_t *c)
{
    if (c->faults & BB_FAULT_CONFIG) {
        return BB_ERR_CONFIG;
    }
    if (c->state == BB_STATE_FAULT) {
        return BB_ERR_FAULT_LATCHED;
    }
    if (!c->cfg.motors_configured) {
        return BB_ERR_MOTORS_NOT_CONFIGURED;
    }
    if (c->state == BB_STATE_IDLE) {
        return BB_ERR_NOT_CALIBRATED;
    }
    if (c->state != BB_STATE_READY || !c->calibrated) {
        return BB_ERR_BUSY;
    }
    if (!bb_ctrl_imu_healthy(c)) {
        return BB_ERR_IMU_INVALID;
    }
    if (fabsf(c->pitch_deg - c->params.trim_deg) > c->params.arm_window_deg) {
        return BB_ERR_TILT_WINDOW;
    }
    bb_pid_reset(&c->pid);
    c->overrun_consec = 0;
    c->state = BB_STATE_ARMED;
    return BB_OK;
}

void bb_ctrl_stop(bb_ctrl_t *c)
{
    switch (c->state) {
    case BB_STATE_ARMED:
        c->state = BB_STATE_READY;
        break;
    case BB_STATE_MOTOR_TEST:
        c->state = c->test_return_state;
        break;
    case BB_STATE_CALIBRATING:
        c->cal_result = BB_CAL_ERR_ABORTED;
        c->state = BB_STATE_IDLE;
        break;
    default:
        break;
    }
    bb_pid_reset(&c->pid);
    motors_off(c);
}

bb_err_t bb_ctrl_clear(bb_ctrl_t *c)
{
    if (c->state != BB_STATE_FAULT) {
        return BB_ERR_NO_FAULT;
    }
    if (c->faults & BB_FAULT_CONFIG) {
        return BB_ERR_CONFIG;
    }
    c->faults = 0;
    c->overrun_consec = 0;
    reset_imu_health(c);
    bb_pid_reset(&c->pid);
    motors_off(c);
    /* Back to a motors-off state only. Arming again takes an explicit `arm`
     * (after `cal` if the fault involved the IMU). */
    c->state = c->calibrated ? BB_STATE_READY : BB_STATE_IDLE;
    return BB_OK;
}

bb_err_t bb_ctrl_zero_trim(bb_ctrl_t *c)
{
    if (bb_ctrl_motors_active(c)) {
        return BB_ERR_ONLY_WHEN_DISARMED;
    }
    if (c->state != BB_STATE_READY) {
        return c->state == BB_STATE_FAULT ? BB_ERR_FAULT_LATCHED : BB_ERR_NOT_CALIBRATED;
    }
    if (!bb_ctrl_imu_healthy(c)) {
        return BB_ERR_IMU_INVALID;
    }
    return bb_ctrl_set_param(c, "trim", c->pitch_deg);
}

bb_err_t bb_ctrl_motor_test(bb_ctrl_t *c, bb_side_t side, float duty,
                            uint32_t duration_ms, int64_t now_us)
{
    if (c->faults & BB_FAULT_CONFIG) {
        return BB_ERR_CONFIG;
    }
    if (c->state == BB_STATE_FAULT) {
        return BB_ERR_FAULT_LATCHED;
    }
    if (!c->cfg.motors_configured) {
        return BB_ERR_MOTORS_NOT_CONFIGURED;
    }
    if (c->state != BB_STATE_IDLE && c->state != BB_STATE_READY) {
        return BB_ERR_BUSY;
    }
    if (!(fabsf(duty) <= c->cfg.test_max_duty) || duration_ms == 0 ||
        duration_ms > c->cfg.test_max_ms) {
        return BB_ERR_RANGE;
    }
    float l = c->params.left_invert ? -duty : duty;
    float r = c->params.right_invert ? -duty : duty;
    c->test_left = (side == BB_SIDE_RIGHT) ? 0.0f : l;
    c->test_right = (side == BB_SIDE_LEFT) ? 0.0f : r;
    c->test_return_state = c->state;
    c->test_end_us = now_us + (int64_t)duration_ms * 1000;
    c->overrun_consec = 0;
    c->state = BB_STATE_MOTOR_TEST;
    return BB_OK;
}
