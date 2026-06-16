/*
 * Host tests for the hardware-independent control core (components/bb_core).
 * Built natively with gcc; no ESP-IDF or hardware involved. See run_tests.sh.
 *
 * These tests check the LOGIC: sign conventions, the control law, the fault
 * state machine and the command parser, using the shipped bb_config.h
 * thresholds. They cannot check wiring, real sensor behaviour, real loop
 * timing on the ESP32, or whether the real robot balances.
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "bb_cmd.h"
#include "bb_config.h"
#include "bb_config_load.h"
#include "bb_ctrl.h"
#include "bb_imu.h"
#include "bb_pid.h"
#include "plant.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#define DEG2RAD (M_PI / 180.0)

/* ------------------------------------------------------- tiny test harness */

static int g_checks, g_failures, g_test_failures;
static const char *g_test;

#define CHECK(cond)                                                              \
    do {                                                                         \
        g_checks++;                                                              \
        if (!(cond)) {                                                           \
            g_failures++;                                                        \
            g_test_failures++;                                                   \
            printf("    FAILED %s:%d: %s\n", __FILE__, __LINE__, #cond);         \
        }                                                                        \
    } while (0)

#define CHECK_NEAR(a, b, tol) CHECK(fabs((double)(a) - (double)(b)) <= (tol))

#define RUN(fn)                                                                  \
    do {                                                                         \
        g_test = #fn;                                                            \
        g_test_failures = 0;                                                     \
        fn();                                                                    \
        printf("[%s] %s\n", g_test_failures ? "FAIL" : " ok ", g_test);          \
    } while (0)

/* ----------------------------------------------------------- test fixtures */

#define PERIOD_US (1000000 / BB_CFG_LOOP_HZ)

typedef struct {
    bb_ctrl_t c;
    int64_t now_us;
    uint32_t rng;
    double gyro_bias_x_dps;     /* injected sensor bias (body X) */
    bb_motor_cmd_t out;
} rig_t;

/* Small deterministic noise so consecutive samples are never bit-identical. */
static int noise(rig_t *r)
{
    r->rng = r->rng * 1664525u + 1013904223u;
    return (int)((r->rng >> 24) % 5) - 2;
}

/* Raw MPU6050 sample for a given specific force (g) and rate (dps) in the
 * BODY frame, pushed back through the configured axis map. */
static bb_imu_raw_t raw_from_body(rig_t *r, const double accel_g[3], const double gyro_dps[3])
{
    const bb_axis_map_t *m = &r->c.cfg.axis_map;
    bb_imu_raw_t raw = { .temp = (int16_t)(100 + noise(r)) };
    for (int i = 0; i < 3; i++) {
        raw.accel[m->axis[i]] =
            (int16_t)lround(m->sign[i] * accel_g[i] * BB_CFG_MPU_ACCEL_LSB_PER_G) + (int16_t)noise(r);
        raw.gyro[m->axis[i]] =
            (int16_t)lround(m->sign[i] * gyro_dps[i] * BB_CFG_MPU_GYRO_LSB_PER_DPS) + (int16_t)noise(r);
    }
    return raw;
}

/* Static robot at a given pitch, optionally rotating at pitch_rate. */
static bb_imu_raw_t raw_at_pitch(rig_t *r, double pitch_deg, double pitch_rate_dps)
{
    double a[3] = { 0.0, -sin(pitch_deg * DEG2RAD), cos(pitch_deg * DEG2RAD) };
    double g[3] = { -pitch_rate_dps + r->gyro_bias_x_dps, 0.0, 0.0 };
    return raw_from_body(r, a, g);
}

static void rig_init(rig_t *r, bool motors_configured)
{
    memset(r, 0, sizeof(*r));
    bb_ctrl_config_t cfg = bb_config_load();
    bb_params_t params = bb_params_load();
    cfg.motors_configured = motors_configured;
    bb_ctrl_init(&r->c, &cfg, &params);
    r->rng = 12345;
    r->now_us = 1000000;
}

static void tick_raw(rig_t *r, bool ok, const bb_imu_raw_t *raw, int64_t dt_us, bool watchdog)
{
    r->now_us += dt_us;
    bb_step_in_t in = { .now_us = r->now_us, .imu_read_ok = ok, .watchdog_tripped = watchdog };
    if (ok) {
        in.raw = *raw;
    }
    bb_ctrl_step(&r->c, &in, &r->out);
}

static void tick(rig_t *r, double pitch_deg, double rate_dps)
{
    bb_imu_raw_t raw = raw_at_pitch(r, pitch_deg, rate_dps);
    tick_raw(r, true, &raw, PERIOD_US, false);
}

static void ticks(rig_t *r, int n, double pitch_deg)
{
    for (int i = 0; i < n; i++) {
        tick(r, pitch_deg, 0.0);
    }
}

static bool motors_off(const rig_t *r)
{
    return !r->out.enable && r->out.left == 0.0f && r->out.right == 0.0f;
}

/* Calibrates at the given static pitch and leaves the rig in READY. */
static void calibrate(rig_t *r, double pitch_deg)
{
    ticks(r, 5, pitch_deg);
    CHECK(bb_ctrl_start_calibration(&r->c) == BB_OK);
    ticks(r, BB_CFG_CAL_SAMPLES + 2, pitch_deg);
    CHECK(r->c.state == BB_STATE_READY);
    CHECK(r->c.cal_result == BB_CAL_OK);
}

static void arm_at(rig_t *r, double pitch_deg)
{
    calibrate(r, pitch_deg);
    CHECK(bb_ctrl_arm(&r->c) == BB_OK);
    CHECK(r->c.state == BB_STATE_ARMED);
}

/* -------------------------------------------------------------- IMU maths */

static void test_axis_map_validation(void)
{
    bb_axis_map_t identity = { { 0, 1, 2 }, { 1, 1, 1 } };
    bb_axis_map_t rotated = { { 1, 2, 0 }, { 1, 1, 1 } };       /* cyclic: proper */
    bb_axis_map_t flipped2 = { { 0, 1, 2 }, { -1, -1, 1 } };    /* 180 deg about Z */
    bb_axis_map_t mirror = { { 0, 1, 2 }, { 1, 1, -1 } };       /* left-handed */
    bb_axis_map_t swap = { { 1, 0, 2 }, { 1, 1, 1 } };          /* left-handed */
    bb_axis_map_t swap_fixed = { { 1, 0, 2 }, { 1, 1, -1 } };
    bb_axis_map_t dup = { { 0, 0, 2 }, { 1, 1, 1 } };
    bb_axis_map_t bad_axis = { { 0, 1, 3 }, { 1, 1, 1 } };
    bb_axis_map_t bad_sign = { { 0, 1, 2 }, { 1, 0, 1 } };
    CHECK(bb_axis_map_valid(&identity));
    CHECK(bb_axis_map_valid(&rotated));
    CHECK(bb_axis_map_valid(&flipped2));
    CHECK(bb_axis_map_valid(&swap_fixed));
    CHECK(!bb_axis_map_valid(&mirror));
    CHECK(!bb_axis_map_valid(&swap));
    CHECK(!bb_axis_map_valid(&dup));
    CHECK(!bb_axis_map_valid(&bad_axis));
    CHECK(!bb_axis_map_valid(&bad_sign));

    /* The configuration that ships in bb_config.h must itself be valid. */
    bb_ctrl_config_t cfg = bb_config_load();
    CHECK(bb_axis_map_valid(&cfg.axis_map));
}

static void test_axis_map_applies_permutation_and_sign(void)
{
    /* Chip mounted with chip Z toward the front, chip Y up, chip X left. */
    bb_axis_map_t m = { { 0, 2, 1 }, { -1, 1, 1 } };
    CHECK(bb_axis_map_valid(&m));
    bb_imu_raw_t raw = { .accel = { 100, 8192, -200 }, .gyro = { 655, 0, 131 } };
    bb_imu_body_t b;
    bb_imu_to_body(&m, 8192.0f, 65.5f, &raw, &b);
    CHECK_NEAR(b.accel_g[0], -100.0 / 8192.0, 1e-6);
    CHECK_NEAR(b.accel_g[1], -200.0 / 8192.0, 1e-6);
    CHECK_NEAR(b.accel_g[2], 1.0, 1e-6);
    CHECK_NEAR(b.gyro_dps[0], -10.0, 1e-4);
    CHECK_NEAR(b.gyro_dps[1], 2.0, 1e-4);
}

static void test_pitch_sign_convention(void)
{
    /* Upright: +1 g on body Z. */
    float up[3] = { 0, 0, 1 };
    CHECK_NEAR(bb_pitch_from_accel_deg(up), 0.0, 1e-4);
    /* Leaning 10 deg forward (+Y): gravity reaction shows up on -Y. */
    float fwd[3] = { 0, -sinf(10 * (float)DEG2RAD), cosf(10 * (float)DEG2RAD) };
    CHECK_NEAR(bb_pitch_from_accel_deg(fwd), 10.0, 1e-3);
    float back[3] = { 0, sinf(25 * (float)DEG2RAD), cosf(25 * (float)DEG2RAD) };
    CHECK_NEAR(bb_pitch_from_accel_deg(back), -25.0, 1e-3);

    /* Tipping forward is a NEGATIVE rotation about body +X. */
    bb_imu_body_t b = { .gyro_dps = { -30.0f, 5.0f, 7.0f } };
    CHECK_NEAR(bb_pitch_rate_dps(&b, NULL), 30.0, 1e-5);
    float bias[3] = { -2.0f, 0, 0 };
    CHECK_NEAR(bb_pitch_rate_dps(&b, bias), 28.0, 1e-5);
}

static void test_complementary_filter(void)
{
    bb_cfilter_t f;
    const float dt = 0.004f, tau = 0.5f;

    /* Does not initialise from an untrusted accelerometer reading. */
    bb_cfilter_reset(&f);
    bb_cfilter_update(&f, 80.0f, 0.0f, dt, tau, false);
    CHECK(!f.initialised);
    bb_cfilter_update(&f, 4.0f, 0.0f, dt, tau, true);
    CHECK(f.initialised);
    CHECK_NEAR(f.pitch_deg, 4.0, 1e-5);

    /* Pure gyro integration when the accelerometer is not trusted. */
    bb_cfilter_set(&f, 0.0f);
    for (int i = 0; i < 250; i++) {
        bb_cfilter_update(&f, 45.0f, 10.0f, dt, tau, false);
    }
    CHECK_NEAR(f.pitch_deg, 10.0, 0.01);

    /* Converges on the accelerometer angle with time constant tau:
     * after 1 tau about 63 %, after 6 tau essentially all of it. */
    bb_cfilter_set(&f, 0.0f);
    for (int i = 0; i < 125; i++) {
        bb_cfilter_update(&f, 10.0f, 0.0f, dt, tau, true);
    }
    CHECK_NEAR(f.pitch_deg, 6.32, 0.15);
    for (int i = 0; i < 625; i++) {
        bb_cfilter_update(&f, 10.0f, 0.0f, dt, tau, true);
    }
    CHECK_NEAR(f.pitch_deg, 10.0, 0.05);

    /* A steady gyro bias leaves a bounded offset of bias * tau. */
    bb_cfilter_set(&f, 0.0f);
    for (int i = 0; i < 2000; i++) {
        bb_cfilter_update(&f, 0.0f, 2.0f, dt, tau, true);
    }
    CHECK_NEAR(f.pitch_deg, 1.0, 0.05);
}

static void feed_cal(bb_cal_t *cal, int n, float gx, float jitter, const float accel[3])
{
    for (int i = 0; i < n; i++) {
        float j = jitter * (float)((i % 5) - 2) / 2.0f;
        bb_imu_body_t s = { .accel_g = { accel[0], accel[1], accel[2] },
                            .gyro_dps = { gx + j, 0.5f, -0.25f } };
        bb_cal_add(cal, &s);
    }
}

static void test_gyro_calibration(void)
{
    bb_ctrl_config_t cfg = bb_config_load();
    const float up[3] = { 0, 0, 1 }, half_g[3] = { 0, 0, 0.5f };
    float bias[3] = { 9, 9, 9 }, mean[3];
    bb_cal_t cal;

    bb_cal_begin(&cal);
    feed_cal(&cal, 500, -1.75f, 0.2f, up);
    CHECK(bb_cal_finish(&cal, &cfg.cal, bias, mean) == BB_CAL_OK);
    CHECK_NEAR(bias[0], -1.75, 0.01);
    CHECK_NEAR(bias[1], 0.5, 1e-4);
    CHECK_NEAR(bias[2], -0.25, 1e-4);
    CHECK_NEAR(mean[2], 1.0, 1e-5);

    /* Robot moved during calibration: rejected, previous bias untouched. */
    bias[0] = 9;
    bb_cal_begin(&cal);
    feed_cal(&cal, 500, 0.0f, BB_CFG_CAL_GYRO_MAX_SPREAD_DPS * 1.5f, up);
    CHECK(bb_cal_finish(&cal, &cfg.cal, bias, mean) == BB_CAL_ERR_MOVING);
    CHECK(bias[0] == 9);

    /* Accelerometer not reading ~1 g (wrong range / not at rest). */
    bb_cal_begin(&cal);
    feed_cal(&cal, 500, 0.0f, 0.1f, half_g);
    CHECK(bb_cal_finish(&cal, &cfg.cal, bias, mean) == BB_CAL_ERR_ACCEL_NORM);

    /* Constant rotation looks "still" by spread but not by magnitude. */
    bb_cal_begin(&cal);
    feed_cal(&cal, 500, BB_CFG_CAL_MAX_BIAS_DPS + 5.0f, 0.1f, up);
    CHECK(bb_cal_finish(&cal, &cfg.cal, bias, mean) == BB_CAL_ERR_BIAS);

    bb_cal_begin(&cal);
    CHECK(bb_cal_finish(&cal, &cfg.cal, bias, mean) == BB_CAL_ERR_IMU);
}

/* -------------------------------------------------------------------- PID */

static void test_pid_proportional_and_damping(void)
{
    bb_pid_t pid;
    bb_pid_gains_t g = { .kp = 0.1f, .ki = 0.0f, .kd = 0.01f, .out_limit = 0.9f, .i_limit = 0.5f };
    bb_pid_reset(&pid);
    /* Forward lean -> positive command (drive toward the lean). */
    CHECK_NEAR(bb_pid_update(&pid, &g, 2.0f, 0.0f, 0.004f), 0.2, 1e-6);
    CHECK_NEAR(bb_pid_update(&pid, &g, -2.0f, 0.0f, 0.004f), -0.2, 1e-6);
    /* Falling forward faster -> more command; rate comes from the gyro. */
    CHECK_NEAR(bb_pid_update(&pid, &g, 2.0f, 10.0f, 0.004f), 0.3, 1e-6);
    /* Returning toward upright -> the rate term opposes (damping). */
    CHECK_NEAR(bb_pid_update(&pid, &g, 2.0f, -10.0f, 0.004f), 0.1, 1e-6);
    CHECK(pid.i_term == 0.0f);
}

static void test_pid_output_limit(void)
{
    bb_pid_t pid;
    bb_pid_gains_t g = { .kp = 1.0f, .ki = 0.0f, .kd = 0.0f, .out_limit = 0.6f, .i_limit = 0.5f };
    bb_pid_reset(&pid);
    CHECK_NEAR(bb_pid_update(&pid, &g, 50.0f, 0.0f, 0.004f), 0.6, 1e-6);
    CHECK(pid.saturated);
    CHECK_NEAR(bb_pid_update(&pid, &g, -50.0f, 0.0f, 0.004f), -0.6, 1e-6);
    CHECK_NEAR(bb_pid_update(&pid, &g, 0.1f, 0.0f, 0.004f), 0.1, 1e-6);
    CHECK(!pid.saturated);
}

static void test_pid_anti_windup(void)
{
    bb_pid_t pid;
    bb_pid_gains_t g = { .kp = 0.1f, .ki = 1.0f, .kd = 0.0f, .out_limit = 0.9f, .i_limit = 0.3f };
    const float dt = 0.004f;

    /* Integrates normally while unsaturated. */
    bb_pid_reset(&pid);
    for (int i = 0; i < 25; i++) {
        bb_pid_update(&pid, &g, 1.0f, 0.0f, dt);
    }
    CHECK_NEAR(pid.i_term, 0.1, 1e-4);

    /* Held far over for 10 s: the I-term must not grow past its clamp ... */
    bb_pid_reset(&pid);
    for (int i = 0; i < 2500; i++) {
        float u = bb_pid_update(&pid, &g, 20.0f, 0.0f, dt);
        CHECK(u <= g.out_limit + 1e-6f);
    }
    CHECK(pid.i_term <= g.i_limit + 1e-6f);
    /* ... and conditional integration stopped it even earlier, because the
     * P-term alone saturated the output. */
    CHECK(pid.i_term < 0.05f);

    /* Clamp also holds when the output never saturates. */
    bb_pid_reset(&pid);
    for (int i = 0; i < 5000; i++) {
        bb_pid_update(&pid, &g, 2.0f, 0.0f, dt);
    }
    CHECK_NEAR(pid.i_term, g.i_limit, 1e-5);
    /* Unwinds as soon as the error reverses (no long overshoot). */
    int steps = 0;
    while (pid.i_term > 0.0f && steps < 10000) {
        bb_pid_update(&pid, &g, -2.0f, 0.0f, dt);
        steps++;
    }
    CHECK(steps <= 40);     /* 0.3 / (1.0 * 2 deg * 4 ms) = 37.5 steps */

    /* Saturated one way, error reverses: integration resumes immediately. */
    bb_pid_reset(&pid);
    pid.i_term = 0.3f;
    g.kp = 0.0f;
    g.out_limit = 0.2f;
    float before = pid.i_term;
    bb_pid_update(&pid, &g, -1.0f, 0.0f, dt);
    CHECK(pid.i_term < before);

    /* ki = 0 disables and clears the integrator. */
    g.ki = 0.0f;
    bb_pid_update(&pid, &g, 1.0f, 0.0f, dt);
    CHECK(pid.i_term == 0.0f);
}

static void test_deadband_and_motor_shape(void)
{
    /* Disabled: pass-through outside the zero window. */
    CHECK_NEAR(bb_deadband_compensate(0.5f, 0.0f, 0.01f), 0.5, 1e-6);
    CHECK(bb_deadband_compensate(0.005f, 0.0f, 0.01f) == 0.0f);
    CHECK(bb_deadband_compensate(-0.005f, 0.2f, 0.01f) == 0.0f);
    /* Enabled: remaps (0,1] onto [db,1], symmetric, monotonic, capped. */
    CHECK_NEAR(bb_deadband_compensate(0.5f, 0.2f, 0.01f), 0.6, 1e-6);
    CHECK_NEAR(bb_deadband_compensate(-0.5f, 0.2f, 0.01f), -0.6, 1e-6);
    CHECK_NEAR(bb_deadband_compensate(1.0f, 0.2f, 0.01f), 1.0, 1e-6);
    CHECK_NEAR(bb_deadband_compensate(3.0f, 0.2f, 0.01f), 1.0, 1e-6);
    CHECK(bb_deadband_compensate(0.02f, 0.2f, 0.01f) > 0.2f);

    float l, r;
    bb_motor_shape_t s = { .deadband = 0.0f, .zero_window = 0.01f, .out_limit = 0.9f };
    bb_motor_shape(0.4f, &s, &l, &r);
    CHECK_NEAR(l, 0.4, 1e-6);
    CHECK_NEAR(r, 0.4, 1e-6);
    s.left_invert = true;
    bb_motor_shape(0.4f, &s, &l, &r);
    CHECK_NEAR(l, -0.4, 1e-6);
    CHECK_NEAR(r, 0.4, 1e-6);
    s.right_invert = true;
    bb_motor_shape(-0.4f, &s, &l, &r);
    CHECK_NEAR(l, 0.4, 1e-6);
    CHECK_NEAR(r, 0.4, 1e-6);
    /* The output limit still applies after deadband compensation. */
    s.deadband = 0.3f;
    bb_motor_shape(1.0f, &s, &l, &r);
    CHECK_NEAR(fabsf(l), 0.9, 1e-6);
    CHECK_NEAR(fabsf(r), 0.9, 1e-6);
}

/* --------------------------------------------------------- command parser */

static bb_cmd_t parse(const char *s)
{
    bb_cmd_t c;
    bb_cmd_parse(s, &c);
    return c;
}

static void test_command_parser(void)
{
    CHECK(parse("").type == BB_CMD_EMPTY);
    CHECK(parse("   \r\n").type == BB_CMD_EMPTY);
    CHECK(parse("help").type == BB_CMD_HELP);
    CHECK(parse("?").type == BB_CMD_HELP);
    CHECK(parse("STATUS").type == BB_CMD_STATUS);
    CHECK(parse("s").type == BB_CMD_STATUS);
    CHECK(parse(" cal ").type == BB_CMD_CAL);
    CHECK(parse("Arm").type == BB_CMD_ARM);
    CHECK(parse("stop").type == BB_CMD_STOP);
    CHECK(parse("disarm").type == BB_CMD_STOP);
    CHECK(parse("x").type == BB_CMD_STOP);
    CHECK(parse("stop now please").type == BB_CMD_STOP);   /* stop is never refused */
    CHECK(parse("clear").type == BB_CMD_CLEAR);
    CHECK(parse("zero").type == BB_CMD_ZERO);
    CHECK(parse("get").type == BB_CMD_GET);

    /* Arming must be exact: no trailing junk, no near-misses. */
    CHECK(parse("arm 1").type == BB_CMD_BAD_ARGS);
    CHECK(parse("armed").type == BB_CMD_UNKNOWN);
    CHECK(parse("ar").type == BB_CMD_UNKNOWN);
    CHECK(parse("clear all").type == BB_CMD_BAD_ARGS);

    bb_cmd_t c = parse("set kp 0.25");
    CHECK(c.type == BB_CMD_SET && !strcmp(c.name, "kp"));
    CHECK_NEAR(c.value, 0.25, 1e-6);
    c = parse("SET Trim -3.2");
    CHECK(c.type == BB_CMD_SET && !strcmp(c.name, "trim"));
    CHECK_NEAR(c.value, -3.2, 1e-6);
    CHECK(parse("set kp").type == BB_CMD_BAD_ARGS);
    CHECK(parse("set kp abc").type == BB_CMD_BAD_ARGS);
    CHECK(parse("set kp 1.0x").type == BB_CMD_BAD_ARGS);
    CHECK(parse("set kp nan").type == BB_CMD_BAD_ARGS);
    CHECK(parse("set kp inf").type == BB_CMD_BAD_ARGS);
    CHECK(parse("set kp 1 2").type == BB_CMD_BAD_ARGS);
    CHECK(parse("set averyveryverylongname 1").type == BB_CMD_BAD_ARGS);

    c = parse("tel 20");
    CHECK(c.type == BB_CMD_TEL);
    CHECK_NEAR(c.value, 20.0, 1e-6);
    CHECK(parse("tel -1").type == BB_CMD_BAD_ARGS);
    CHECK(parse("tel").type == BB_CMD_BAD_ARGS);

    c = parse("test l 0.3");
    CHECK(c.type == BB_CMD_TEST && c.side == BB_SIDE_LEFT && c.duration_ms == 0);
    CHECK_NEAR(c.value, 0.3, 1e-6);
    c = parse("test right -0.25 500");
    CHECK(c.type == BB_CMD_TEST && c.side == BB_SIDE_RIGHT && c.duration_ms == 500);
    CHECK_NEAR(c.value, -0.25, 1e-6);
    CHECK(parse("test b 0.2 1500").side == BB_SIDE_BOTH);
    CHECK(parse("test q 0.2").type == BB_CMD_BAD_ARGS);
    CHECK(parse("test l").type == BB_CMD_BAD_ARGS);
    CHECK(parse("test l 0.2 0").type == BB_CMD_BAD_ARGS);
    CHECK(parse("test l 0.2 -5").type == BB_CMD_BAD_ARGS);

    CHECK(parse("launch").type == BB_CMD_UNKNOWN);
    char longline[200];
    memset(longline, 'a', sizeof(longline) - 1);
    longline[sizeof(longline) - 1] = '\0';
    CHECK(parse(longline).type == BB_CMD_UNKNOWN);
}

/* ----------------------------------------------- state machine and safety */

static void test_boot_state_is_motors_off(void)
{
    rig_t r;
    rig_init(&r, true);
    CHECK(r.c.state == BB_STATE_IDLE);
    CHECK(r.c.faults == 0);
    CHECK(!r.c.calibrated);
    /* Balanced, healthy sensor, plenty of time: still nothing moves. */
    ticks(&r, 2000, 0.0);
    CHECK(r.c.state == BB_STATE_IDLE);
    CHECK(motors_off(&r));
    /* Even tilted: no output and no fault without arming. */
    ticks(&r, 500, 40.0);
    CHECK(r.c.state == BB_STATE_IDLE);
    CHECK(motors_off(&r));
}

static void test_shipped_config_keeps_motors_disabled(void)
{
#if !BB_CFG_MOTORS_CONFIGURED
    /* The repository's provisional bb_config.h has no verified pins, so the
     * controller must refuse every path to motor output. */
    rig_t r;
    memset(&r, 0, sizeof(r));
    bb_ctrl_config_t cfg = bb_config_load();
    bb_params_t params = bb_params_load();
    CHECK(!cfg.motors_configured);
    bb_ctrl_init(&r.c, &cfg, &params);
    r.rng = 1;
    r.now_us = 1000000;
    calibrate(&r, 0.0);
    CHECK(bb_ctrl_arm(&r.c) == BB_ERR_MOTORS_NOT_CONFIGURED);
    CHECK(bb_ctrl_motor_test(&r.c, BB_SIDE_BOTH, 0.2f, 500, r.now_us) ==
          BB_ERR_MOTORS_NOT_CONFIGURED);
    ticks(&r, 100, 0.0);
    CHECK(r.c.state == BB_STATE_READY);
    CHECK(motors_off(&r));
#else
    printf("    (skipped: bb_config.h has motor outputs configured)\n");
#endif
}

static void test_arming_requirements(void)
{
    rig_t r;
    rig_init(&r, true);
    ticks(&r, 10, 0.0);

    /* Not calibrated. */
    CHECK(bb_ctrl_arm(&r.c) == BB_ERR_NOT_CALIBRATED);
    CHECK(r.c.state == BB_STATE_IDLE);

    /* Busy while calibrating; calibration alone never arms. */
    CHECK(bb_ctrl_start_calibration(&r.c) == BB_OK);
    tick(&r, 0.0, 0.0);
    CHECK(bb_ctrl_arm(&r.c) == BB_ERR_BUSY);
    ticks(&r, BB_CFG_CAL_SAMPLES + 2, 0.0);
    CHECK(r.c.state == BB_STATE_READY);
    ticks(&r, 500, 0.0);
    CHECK(r.c.state == BB_STATE_READY);
    CHECK(motors_off(&r));

    /* Too far from the balance point. */
    ticks(&r, 1500, BB_CFG_ARM_WINDOW_DEG + 3.0);
    CHECK(bb_ctrl_arm(&r.c) == BB_ERR_TILT_WINDOW);
    CHECK(r.c.state == BB_STATE_READY);

    /* A read failure right before arming. */
    ticks(&r, 1500, 0.0);
    tick_raw(&r, false, NULL, PERIOD_US, false);
    CHECK(bb_ctrl_arm(&r.c) == BB_ERR_IMU_INVALID);
    tick(&r, 0.0, 0.0);

    /* All conditions met. */
    CHECK(bb_ctrl_arm(&r.c) == BB_OK);
    CHECK(r.c.state == BB_STATE_ARMED);
    CHECK(bb_ctrl_arm(&r.c) == BB_ERR_BUSY);
    tick(&r, 0.0, 0.0);
    CHECK(r.out.enable);
}

static void test_calibration_rejects_motion_and_removes_bias(void)
{
    rig_t r;
    rig_init(&r, true);
    ticks(&r, 5, 0.0);
    CHECK(bb_ctrl_start_calibration(&r.c) == BB_OK);
    for (int i = 0; i < BB_CFG_CAL_SAMPLES + 2; i++) {
        tick(&r, 0.0, (i % 50 < 25) ? 6.0 : -6.0);     /* being wobbled */
    }
    CHECK(r.c.state == BB_STATE_IDLE);
    CHECK(r.c.cal_result == BB_CAL_ERR_MOVING);
    CHECK(!r.c.calibrated);
    CHECK(bb_ctrl_arm(&r.c) == BB_ERR_NOT_CALIBRATED);

    /* A sensor with a 3 dps zero-rate offset, held still at 2 deg. */
    r.gyro_bias_x_dps = 3.0;
    calibrate(&r, 2.0);
    CHECK_NEAR(r.c.gyro_bias_dps[0], 3.0, 0.05);
    ticks(&r, 1000, 2.0);
    CHECK_NEAR(r.c.rate_dps, 0.0, 0.1);
    CHECK_NEAR(r.c.pitch_deg, 2.0, 0.1);

    /* Read failures during calibration abort it without latching a fault. */
    CHECK(bb_ctrl_start_calibration(&r.c) == BB_OK);
    ticks(&r, 10, 2.0);
    for (unsigned i = 0; i < BB_CFG_IMU_MAX_CONSEC_FAIL; i++) {
        tick_raw(&r, false, NULL, PERIOD_US, false);
    }
    CHECK(r.c.state == BB_STATE_IDLE);
    CHECK(r.c.cal_result == BB_CAL_ERR_IMU);
    CHECK(!r.c.calibrated);
}

static void test_armed_output_direction(void)
{
    rig_t r;
    rig_init(&r, true);
    arm_at(&r, 0.0);

    tick(&r, 3.0, 0.0);     /* leaning forward */
    for (int i = 0; i < 100; i++) tick(&r, 3.0, 0.0);
    CHECK(r.out.enable);
    CHECK(r.out.left > 0.0f && r.out.right > 0.0f);     /* drive forward, under the lean */
    CHECK(r.out.left == r.out.right);
    CHECK(fabsf(r.out.left) <= BB_CFG_OUTPUT_LIMIT + 1e-6f);

    for (int i = 0; i < 600; i++) tick(&r, -3.0, 0.0);  /* leaning backward */
    CHECK(r.out.left < 0.0f && r.out.right < 0.0f);

    /* Disarm, flip one motor, re-arm: only that side changes sign. */
    bb_ctrl_stop(&r.c);
    CHECK(r.c.state == BB_STATE_READY);
    CHECK(bb_ctrl_set_param(&r.c, "linv", 1.0f) == BB_OK);
    ticks(&r, 1500, 0.0);
    CHECK(bb_ctrl_arm(&r.c) == BB_OK);
    for (int i = 0; i < 100; i++) tick(&r, 3.0, 0.0);
    CHECK(r.out.left < 0.0f && r.out.right > 0.0f);

    /* Trim shifts the balance point: at pitch == trim the command is ~0. */
    bb_ctrl_stop(&r.c);
    CHECK(bb_ctrl_set_param(&r.c, "linv", 0.0f) == BB_OK);
    CHECK(bb_ctrl_set_param(&r.c, "ki", 0.0f) == BB_OK);
    CHECK(bb_ctrl_set_param(&r.c, "trim", 3.0f) == BB_OK);
    ticks(&r, 2500, 3.0);
    CHECK(bb_ctrl_arm(&r.c) == BB_OK);
    ticks(&r, 50, 3.0);
    CHECK(fabsf(r.c.u) < 0.02f);
}

static void test_disarm_command(void)
{
    rig_t r;
    rig_init(&r, true);
    arm_at(&r, 0.0);
    for (int i = 0; i < 50; i++) tick(&r, 2.0, 0.0);
    CHECK(r.out.enable);
    bb_ctrl_stop(&r.c);
    CHECK(r.c.state == BB_STATE_READY);
    tick(&r, 2.0, 0.0);
    CHECK(motors_off(&r));
    ticks(&r, 1000, 2.0);
    CHECK(r.c.state == BB_STATE_READY);     /* stays disarmed */
    CHECK(motors_off(&r));
    CHECK(r.c.faults == 0);
    /* Stop when already stopped is harmless. */
    bb_ctrl_stop(&r.c);
    CHECK(r.c.state == BB_STATE_READY);
}

/* After any fault: motors off this tick, latched, no auto re-arm. */
static void expect_latched_fault(rig_t *r, uint32_t bit)
{
    CHECK(r->c.state == BB_STATE_FAULT);
    CHECK((r->c.faults & bit) != 0);
    CHECK(motors_off(r));
    /* Conditions become perfect again for 8 s: it must stay off. */
    for (int i = 0; i < 2000; i++) {
        tick(r, 0.0, 0.0);
        if (r->out.enable || r->c.state != BB_STATE_FAULT) {
            CHECK(!"motors re-enabled or state left FAULT without `clear`");
            break;
        }
    }
    CHECK(bb_ctrl_arm(&r->c) == BB_ERR_FAULT_LATCHED);
    CHECK(bb_ctrl_motor_test(&r->c, BB_SIDE_BOTH, 0.2f, 500, r->now_us) == BB_ERR_FAULT_LATCHED);
    CHECK(bb_ctrl_start_calibration(&r->c) == BB_ERR_FAULT_LATCHED);
    CHECK(r->c.state == BB_STATE_FAULT);
}

static void test_fault_excessive_tilt(void)
{
    rig_t r;
    rig_init(&r, true);
    arm_at(&r, 0.0);
    /* Fall over forward at 60 deg/s. */
    double pitch = 0.0;
    int steps = 0;
    while (r.c.state == BB_STATE_ARMED && steps < 1000) {
        pitch += 60.0 * 0.004;
        tick(&r, pitch, 60.0);
        steps++;
    }
    CHECK(r.c.faults == BB_FAULT_TILT);
    /* Tripped close to the configured limit, well before floor contact (49 deg). */
    CHECK(pitch > BB_CFG_TILT_LIMIT_DEG - 1.0 && pitch < BB_CFG_TILT_LIMIT_DEG + 3.0);
    expect_latched_fault(&r, BB_FAULT_TILT);

    /* Clearing returns to READY (tilt does not invalidate calibration),
     * with the motors still off until an explicit arm. */
    CHECK(bb_ctrl_clear(&r.c) == BB_OK);
    CHECK(r.c.state == BB_STATE_READY);
    ticks(&r, 500, 0.0);
    CHECK(r.c.state == BB_STATE_READY);
    CHECK(motors_off(&r));
    CHECK(bb_ctrl_clear(&r.c) == BB_ERR_NO_FAULT);
    CHECK(bb_ctrl_arm(&r.c) == BB_OK);

    /* Backward fall trips too; the limit is relative to trim. */
    bb_ctrl_stop(&r.c);
    CHECK(bb_ctrl_set_param(&r.c, "trim", 4.0f) == BB_OK);
    ticks(&r, 2500, 4.0);
    CHECK(bb_ctrl_arm(&r.c) == BB_OK);
    pitch = 4.0;
    steps = 0;
    while (r.c.state == BB_STATE_ARMED && steps < 1000) {
        pitch -= 60.0 * 0.004;
        tick(&r, pitch, -60.0);
        steps++;
    }
    CHECK(r.c.faults == BB_FAULT_TILT);
    CHECK(pitch < 4.0 - BB_CFG_TILT_LIMIT_DEG + 1.0 && pitch > 4.0 - BB_CFG_TILT_LIMIT_DEG - 3.0);
}

static void test_fault_imu_read_failure(void)
{
    rig_t r;
    rig_init(&r, true);
    arm_at(&r, 0.0);
    for (int i = 0; i < 50; i++) tick(&r, 1.0, 0.0);
    bb_motor_cmd_t before = r.out;
    CHECK(before.enable);

    /* One missed sample is tolerated: previous command held for one period. */
    tick_raw(&r, false, NULL, PERIOD_US, false);
    CHECK(r.c.state == BB_STATE_ARMED);
    CHECK(r.out.enable && r.out.left == before.left);
    tick(&r, 1.0, 0.0);
    CHECK(r.c.state == BB_STATE_ARMED);

    /* Consecutive failures up to the threshold: fault on that very tick. */
    for (unsigned i = 0; i < BB_CFG_IMU_MAX_CONSEC_FAIL; i++) {
        CHECK(r.c.state == BB_STATE_ARMED);
        tick_raw(&r, false, NULL, PERIOD_US, false);
    }
    CHECK(r.c.faults & BB_FAULT_IMU_READ);
    CHECK(!r.c.calibrated);     /* sensor may have reset: calibration void */
    expect_latched_fault(&r, BB_FAULT_IMU_READ);

    /* Clear goes to IDLE, and arming needs a fresh calibration. */
    CHECK(bb_ctrl_clear(&r.c) == BB_OK);
    CHECK(r.c.state == BB_STATE_IDLE);
    ticks(&r, 100, 0.0);
    CHECK(bb_ctrl_arm(&r.c) == BB_ERR_NOT_CALIBRATED);
    CHECK(motors_off(&r));

    /* A dead sensor after clear simply stays safe. */
    for (int i = 0; i < 100; i++) tick_raw(&r, false, NULL, PERIOD_US, false);
    CHECK(motors_off(&r));
    CHECK(bb_ctrl_arm(&r.c) != BB_OK);
}

static void test_fault_imu_stale_and_frozen(void)
{
    /* Frozen: reads "succeed" but return the same bytes (hung/sleeping chip). */
    rig_t r;
    rig_init(&r, true);
    arm_at(&r, 0.0);
    bb_imu_raw_t frozen = raw_at_pitch(&r, 0.5, 0.0);
    int steps = 0;
    while (r.c.state == BB_STATE_ARMED && steps < 1000) {
        tick_raw(&r, true, &frozen, PERIOD_US, false);
        steps++;
    }
    CHECK(r.c.faults & BB_FAULT_IMU_STALE);
    CHECK(steps <= BB_CFG_IMU_FROZEN_SAMPLES + 2);
    expect_latched_fault(&r, BB_FAULT_IMU_STALE);

    /* Stale: the newest good sample is older than the limit. */
    rig_init(&r, true);
    arm_at(&r, 0.0);
    ticks(&r, 10, 0.0);
    tick_raw(&r, false, NULL, BB_CFG_IMU_STALE_US + 1000, false);
    CHECK(r.c.state == BB_STATE_FAULT);
    CHECK(r.c.faults & BB_FAULT_IMU_STALE);
    CHECK(motors_off(&r));

    /* An IMU failure while merely READY also latches (never arm on a bad sensor). */
    rig_init(&r, true);
    calibrate(&r, 0.0);
    for (unsigned i = 0; i < BB_CFG_IMU_MAX_CONSEC_FAIL; i++) {
        tick_raw(&r, false, NULL, PERIOD_US, false);
    }
    CHECK(r.c.state == BB_STATE_FAULT);
    CHECK(bb_ctrl_arm(&r.c) == BB_ERR_FAULT_LATCHED);
}

static void test_fault_imu_implausible_data(void)
{
    rig_t r;
    rig_init(&r, true);
    arm_at(&r, 0.0);
    /* Accelerometer reads ~0 g on every axis (e.g. bus returning zeros). */
    const double zero_a[3] = { 0, 0, 0 }, zero_g[3] = { 0, 0, 0 };
    int steps = 0;
    while (r.c.state == BB_STATE_ARMED && steps < 1000) {
        bb_imu_raw_t raw = raw_from_body(&r, zero_a, zero_g);
        tick_raw(&r, true, &raw, PERIOD_US, false);
        steps++;
    }
    CHECK(r.c.faults & BB_FAULT_IMU_RANGE);
    CHECK(steps <= BB_CFG_IMU_RANGE_SAMPLES + 1);
    expect_latched_fault(&r, BB_FAULT_IMU_RANGE);

    /* A brief accelerometer spike below the sample threshold is not a fault,
     * and is not blended into the angle either. */
    rig_init(&r, true);
    arm_at(&r, 0.0);
    const double spike[3] = { 0, 3.0, 2.5 };    /* |a| ~3.9 g */
    for (int i = 0; i < BB_CFG_IMU_RANGE_SAMPLES - 5; i++) {
        bb_imu_raw_t raw = raw_from_body(&r, spike, zero_g);
        tick_raw(&r, true, &raw, PERIOD_US, false);
    }
    CHECK(r.c.state == BB_STATE_ARMED);
    CHECK_NEAR(r.c.pitch_deg, 0.0, 0.5);
}

static void test_fault_loop_timing(void)
{
    rig_t r;
    const bb_imu_raw_t *none = NULL;
    (void)none;

    /* A single moderate overrun is counted but tolerated. */
    rig_init(&r, true);
    arm_at(&r, 0.0);
    bb_imu_raw_t raw = raw_at_pitch(&r, 0.0, 0.0);
    tick_raw(&r, true, &raw, BB_CFG_LOOP_OVERRUN_US + 500, false);
    CHECK(r.c.state == BB_STATE_ARMED);
    CHECK(r.c.overrun_count == 1);
    CHECK(r.c.dt_us == BB_CFG_LOOP_OVERRUN_US + 500);  /* dt is measured, not assumed */
    ticks(&r, 10, 0.0);
    CHECK(r.c.state == BB_STATE_ARMED);

    /* Consecutive overruns: fault. */
    for (int i = 0; i < BB_CFG_LOOP_OVERRUN_MAX_CONSEC; i++) {
        CHECK(r.c.state == BB_STATE_ARMED);
        raw = raw_at_pitch(&r, 0.0, 0.0);
        tick_raw(&r, true, &raw, BB_CFG_LOOP_OVERRUN_US + 500, false);
    }
    CHECK(r.c.faults == BB_FAULT_LOOP_TIMING);
    expect_latched_fault(&r, BB_FAULT_LOOP_TIMING);
    /* Timing faults keep the calibration. */
    CHECK(bb_ctrl_clear(&r.c) == BB_OK);
    CHECK(r.c.state == BB_STATE_READY);

    /* One very long period: immediate fault. */
    rig_init(&r, true);
    arm_at(&r, 0.0);
    raw = raw_at_pitch(&r, 0.0, 0.0);
    tick_raw(&r, true, &raw, BB_CFG_LOOP_HARD_LIMIT_US + 500, false);
    CHECK(r.c.state == BB_STATE_FAULT);
    CHECK(r.c.faults & BB_FAULT_LOOP_TIMING);
    CHECK(motors_off(&r));

    /* External watchdog trip reported by the firmware. */
    rig_init(&r, true);
    arm_at(&r, 0.0);
    raw = raw_at_pitch(&r, 0.0, 0.0);
    tick_raw(&r, true, &raw, PERIOD_US, true);
    CHECK(r.c.state == BB_STATE_FAULT);
    CHECK(r.c.faults & BB_FAULT_LOOP_TIMING);
    CHECK(motors_off(&r));

    /* While disarmed, slow ticks are recorded but are not faults. */
    rig_init(&r, true);
    calibrate(&r, 0.0);
    raw = raw_at_pitch(&r, 0.0, 0.0);
    tick_raw(&r, true, &raw, 9000, true);
    raw = raw_at_pitch(&r, 0.0, 0.0);
    tick_raw(&r, true, &raw, 9000, false);
    CHECK(r.c.state == BB_STATE_READY);
    CHECK(r.c.overrun_count == 2);
    /* ... and do not count against a later arm. */
    ticks(&r, 5, 0.0);
    CHECK(bb_ctrl_arm(&r.c) == BB_OK);
    tick(&r, 0.0, 0.0);
    CHECK(r.c.state == BB_STATE_ARMED);
}

static void test_invalid_config_locks_out(void)
{
    bb_ctrl_config_t cfg = bb_config_load();
    bb_params_t params = bb_params_load();
    cfg.motors_configured = true;
    cfg.axis_map.sign[2] = (int8_t)-cfg.axis_map.sign[2];  /* mirror: impossible mounting */
    rig_t r;
    memset(&r, 0, sizeof(r));
    bb_ctrl_init(&r.c, &cfg, &params);
    r.now_us = 1000000;
    CHECK(r.c.state == BB_STATE_FAULT);
    CHECK(r.c.faults & BB_FAULT_CONFIG);
    CHECK(bb_ctrl_clear(&r.c) == BB_ERR_CONFIG);
    CHECK(bb_ctrl_start_calibration(&r.c) == BB_ERR_CONFIG);
    CHECK(bb_ctrl_arm(&r.c) == BB_ERR_CONFIG);
    CHECK(bb_ctrl_motor_test(&r.c, BB_SIDE_LEFT, 0.2f, 100, r.now_us) == BB_ERR_CONFIG);
    ticks(&r, 100, 0.0);
    CHECK(motors_off(&r));

    /* Out-of-range default gains are a configuration error too. */
    cfg = bb_config_load();
    params.out_limit = 1.5f;
    bb_ctrl_init(&r.c, &cfg, &params);
    CHECK(r.c.faults & BB_FAULT_CONFIG);
}

static void test_motor_test_pulse(void)
{
    rig_t r;
    rig_init(&r, true);
    ticks(&r, 5, 0.0);

    /* Allowed without calibration (robot on a stand), within limits only. */
    CHECK(bb_ctrl_motor_test(&r.c, BB_SIDE_LEFT, BB_CFG_TEST_MAX_DUTY + 0.05f, 500, r.now_us) ==
          BB_ERR_RANGE);
    CHECK(bb_ctrl_motor_test(&r.c, BB_SIDE_LEFT, 0.2f, BB_CFG_TEST_MAX_MS + 1, r.now_us) ==
          BB_ERR_RANGE);
    CHECK(bb_ctrl_motor_test(&r.c, BB_SIDE_LEFT, 0.2f, 0, r.now_us) == BB_ERR_RANGE);
    CHECK(bb_ctrl_motor_test(&r.c, BB_SIDE_LEFT, NAN, 100, r.now_us) == BB_ERR_RANGE);
    CHECK(r.c.state == BB_STATE_IDLE);

    CHECK(bb_ctrl_motor_test(&r.c, BB_SIDE_LEFT, 0.3f, 200, r.now_us) == BB_OK);
    tick(&r, 0.0, 0.0);
    CHECK(r.c.state == BB_STATE_MOTOR_TEST);
    CHECK(r.out.enable);
    CHECK_NEAR(r.out.left, 0.3, 1e-6);
    CHECK(r.out.right == 0.0f);
    CHECK(bb_ctrl_arm(&r.c) == BB_ERR_BUSY);
    CHECK(bb_ctrl_set_param(&r.c, "linv", 1.0f) == BB_ERR_ONLY_WHEN_DISARMED);

    /* Ends by itself after the requested time, back to the previous state. */
    ticks(&r, 60, 0.0);     /* 240 ms */
    CHECK(r.c.state == BB_STATE_IDLE);
    CHECK(motors_off(&r));

    /* Right side, reversed, with inversion applied; stop aborts early. */
    CHECK(bb_ctrl_set_param(&r.c, "rinv", 1.0f) == BB_OK);
    CHECK(bb_ctrl_motor_test(&r.c, BB_SIDE_RIGHT, 0.25f, 2000, r.now_us) == BB_OK);
    tick(&r, 0.0, 0.0);
    CHECK(r.out.left == 0.0f);
    CHECK_NEAR(r.out.right, -0.25, 1e-6);
    bb_ctrl_stop(&r.c);
    tick(&r, 0.0, 0.0);
    CHECK(r.c.state == BB_STATE_IDLE);
    CHECK(motors_off(&r));

    /* Works on a dead IMU (not needed for a wheel direction check) ... */
    CHECK(bb_ctrl_motor_test(&r.c, BB_SIDE_BOTH, -0.2f, 100, r.now_us) == BB_OK);
    tick_raw(&r, false, NULL, PERIOD_US, false);
    CHECK(r.out.enable);
    /* ... but a stalled control loop still kills it. */
    tick_raw(&r, false, NULL, PERIOD_US, true);
    CHECK(r.c.state == BB_STATE_FAULT);
    CHECK(motors_off(&r));
}

static void test_parameter_setting(void)
{
    rig_t r;
    rig_init(&r, true);
    float v;

    CHECK(bb_ctrl_set_param(&r.c, "kp", 0.3f) == BB_OK);
    CHECK(bb_ctrl_get_param(&r.c, "kp", &v) && v == 0.3f);
    CHECK(bb_ctrl_set_param(&r.c, "bogus", 1.0f) == BB_ERR_UNKNOWN_PARAM);
    CHECK(!bb_ctrl_get_param(&r.c, "bogus", &v));
    CHECK(bb_ctrl_set_param(&r.c, "kp", -0.1f) == BB_ERR_RANGE);
    CHECK(bb_ctrl_set_param(&r.c, "kp", NAN) == BB_ERR_RANGE);
    CHECK(bb_ctrl_set_param(&r.c, "outlim", 1.01f) == BB_ERR_RANGE);
    CHECK(bb_ctrl_set_param(&r.c, "tiltlim", 80.0f) == BB_ERR_RANGE);   /* past floor contact */
    CHECK(bb_ctrl_set_param(&r.c, "linv", 0.5f) == BB_ERR_RANGE);
    CHECK(bb_ctrl_get_param(&r.c, "kp", &v) && v == 0.3f);              /* unchanged by rejects */

    /* Every listed parameter can be read, and its shipped default is in range. */
    rig_init(&r, true);
    CHECK(r.c.faults == 0);
    for (unsigned i = 0; i < bb_param_count(); i++) {
        const bb_param_info_t *info = bb_param_info(i);
        CHECK(bb_ctrl_get_param(&r.c, info->name, &v));
        CHECK(v >= info->min && v <= info->max);
    }

    /* While armed: gains/trim are live, safety limits and directions are not. */
    arm_at(&r, 0.0);
    CHECK(bb_ctrl_set_param(&r.c, "kp", 0.2f) == BB_OK);
    CHECK(bb_ctrl_set_param(&r.c, "trim", 0.5f) == BB_OK);
    CHECK(bb_ctrl_set_param(&r.c, "tiltlim", 40.0f) == BB_ERR_ONLY_WHEN_DISARMED);
    CHECK(bb_ctrl_set_param(&r.c, "armwin", 10.0f) == BB_ERR_ONLY_WHEN_DISARMED);
    CHECK(bb_ctrl_set_param(&r.c, "rinv", 1.0f) == BB_ERR_ONLY_WHEN_DISARMED);
    CHECK(bb_ctrl_zero_trim(&r.c) == BB_ERR_ONLY_WHEN_DISARMED);

    /* zero: captures the current pitch as trim, only when READY. */
    bb_ctrl_stop(&r.c);
    ticks(&r, 2500, 2.5);
    CHECK(bb_ctrl_zero_trim(&r.c) == BB_OK);
    CHECK_NEAR(r.c.params.trim_deg, 2.5, 0.1);
    rig_init(&r, true);
    ticks(&r, 10, 2.5);
    CHECK(bb_ctrl_zero_trim(&r.c) == BB_ERR_NOT_CALIBRATED);
}

/* ------------------------------------------- closed loop against the plant */

typedef struct {
    bool fell;              /* tilt fault tripped */
    double max_lean_deg;    /* max |pitch - balance| while armed */
    double final_lean_deg;
    double max_travel_m;
    double t_fault_s;
} sim_result_t;

typedef struct {
    double lean0_deg;       /* initial centre-of-mass lean from balance */
    double trim_error_deg;  /* error in the configured balance point */
    bool invert_motors;     /* direction configured backwards */
    int extra_delay_periods;
    double seconds;
    double tau_s;           /* 0 = shipped default */
    bool ideal_accel;       /* true: accelerometer sees gravity only */
    double kp, ki, kd;      /* 0 = shipped default (ki: negative = force zero) */
} sim_opts_t;

/* Runs the real controller (estimator + PID + fault logic) at 250 Hz against
 * the 1 ms plant. The IMU sample includes the linear and centripetal
 * acceleration at the sensor's height, and is delayed by one control period. */
static sim_result_t run_closed_loop(const sim_opts_t *o)
{
    const double imu_height_m = 0.054;      /* IMU plinth above the axle (CAD imu_z) */
    rig_t r;
    plant_params_t pp;
    plant_state_t ps = { 0 };
    sim_result_t res = { 0 };
    double balance = plant_balance_pitch_deg();

    rig_init(&r, true);
    plant_default_params(&pp);
    r.gyro_bias_x_dps = 1.5;                /* removed by calibration */
    ps.theta = o->lean0_deg * DEG2RAD;
    double pitch0 = plant_chassis_pitch_deg(&ps);

    CHECK(bb_ctrl_set_param(&r.c, "trim", (float)(balance + o->trim_error_deg)) == BB_OK);
    CHECK(bb_ctrl_set_param(&r.c, "armwin", 10.0f) == BB_OK);
    if (o->tau_s > 0.0) {
        CHECK(bb_ctrl_set_param(&r.c, "tau", (float)o->tau_s) == BB_OK);
    }
    if (o->kp > 0.0) {
        CHECK(bb_ctrl_set_param(&r.c, "kp", (float)o->kp) == BB_OK);
    }
    if (o->ki != 0.0) {
        CHECK(bb_ctrl_set_param(&r.c, "ki", o->ki < 0.0 ? 0.0f : (float)o->ki) == BB_OK);
    }
    if (o->kd > 0.0) {
        CHECK(bb_ctrl_set_param(&r.c, "kd", (float)o->kd) == BB_OK);
    }
    if (o->invert_motors) {
        CHECK(bb_ctrl_set_param(&r.c, "linv", 1.0f) == BB_OK);
        CHECK(bb_ctrl_set_param(&r.c, "rinv", 1.0f) == BB_OK);
    }
    /* Held still by hand at the starting pitch: calibrate, then arm + release. */
    calibrate(&r, pitch0);
    CHECK(bb_ctrl_arm(&r.c) == BB_OK);

    enum { DELAY_MAX = 16 };
    bb_imu_raw_t delay_line[DELAY_MAX];
    int delay = 1 + o->extra_delay_periods;
    for (int i = 0; i < DELAY_MAX; i++) {
        delay_line[i] = raw_at_pitch(&r, pitch0, 0.0);
    }
    int head = 0;
    double duty = 0.0;
    int n_ticks = (int)(o->seconds * BB_CFG_LOOP_HZ);

    for (int k = 0; k < n_ticks; k++) {
        double xacc = 0, wacc = 0;
        for (int sub = 0; sub < 4; sub++) {     /* 4 x 1 ms per control period */
            double xa, wa;
            plant_step(&ps, &pp, duty, 0.001, &xa, &wa);
            if (sub == 3) {
                xacc = xa;
                wacc = wa;
            }
        }
        double phi = plant_chassis_pitch_deg(&ps) * DEG2RAD;
        /* Acceleration of the IMU in the world, then specific force in body axes. */
        double ay = xacc + imu_height_m * (cos(phi) * wacc - sin(phi) * ps.w * ps.w);
        double az = -imu_height_m * (sin(phi) * wacc + cos(phi) * ps.w * ps.w);
        double g = 9.80665;
        if (o->ideal_accel) {
            ay = 0.0;
            az = 0.0;
        }
        double f_body[3] = { 0.0, (ay * cos(phi) - (az + g) * sin(phi)) / g,
                             (ay * sin(phi) + (az + g) * cos(phi)) / g };
        double gyro[3] = { -ps.w / DEG2RAD + r.gyro_bias_x_dps, 0.0, 0.0 };
        delay_line[head] = raw_from_body(&r, f_body, gyro);
        bb_imu_raw_t sample = delay_line[(head + DELAY_MAX - (delay - 1)) % DELAY_MAX];
        head = (head + 1) % DELAY_MAX;

        tick_raw(&r, true, &sample, PERIOD_US, false);
        /* Both wheels are driven together in this planar model. */
        duty = r.out.enable ? 0.5 * (r.out.left + r.out.right) : 0.0;

        double lean = plant_chassis_pitch_deg(&ps) - balance;
        if (r.c.state == BB_STATE_ARMED) {
            if (fabs(lean) > res.max_lean_deg) res.max_lean_deg = fabs(lean);
            if (fabs(ps.x) > res.max_travel_m) res.max_travel_m = fabs(ps.x);
        } else if (!res.fell) {
            res.fell = true;
            res.t_fault_s = k * 0.004;
            CHECK(r.c.faults & BB_FAULT_TILT);
            CHECK(motors_off(&r));
        }
        res.final_lean_deg = lean;
        if (res.fell) {
            break;
        }
    }
    return res;
}

/* The offline study's gains (V/rad, 4.5 V limit) in this firmware's units. */
#define STUDY_KP 0.1745
#define STUDY_KI 0.2793
#define STUDY_KD 0.00524

static void print_sim(const char *label, const sim_result_t *r)
{
    if (r->fell) {
        printf("    sim %-34s FELL at %.2f s (tilt fault latched, motors off)\n", label,
               r->t_fault_s);
    } else {
        printf("    sim %-34s upright: max lean %.2f deg, final %.2f deg, travel %.2f m\n",
               label, r->max_lean_deg, r->final_lean_deg, r->max_travel_m);
    }
}

static void test_closed_loop_reproduces_study_with_ideal_angle(void)
{
    /* SIMULATION ONLY. With a gravity-only accelerometer (the study's
     * "perfect angle" assumption) and the study's gains, the firmware's
     * control law must reproduce the study's +/-5 deg recovery. This checks
     * signs, units and the gain conversion, not the real robot. */
    for (int sign = -1; sign <= 1; sign += 2) {
        sim_opts_t o = { .lean0_deg = sign * 5.0, .seconds = 10.0, .ideal_accel = true,
                         .tau_s = 0.5, .kp = STUDY_KP, .ki = STUDY_KI, .kd = STUDY_KD };
        sim_result_t r = run_closed_loop(&o);
        print_sim(sign > 0 ? "study gains, ideal angle, +5 deg" : "study gains, ideal angle, -5 deg", &r);
        CHECK(!r.fell);
        CHECK(fabs(r.final_lean_deg) < 0.5);
        CHECK(r.max_travel_m < 1.0);
    }
}

static void test_closed_loop_shipped_defaults_with_accel_coupling(void)
{
    /* SIMULATION ONLY. Shipped bb_config.h gains and filter, with the
     * accelerometer also sensing the robot's own acceleration. */
    for (int sign = -1; sign <= 1; sign += 2) {
        sim_opts_t o = { .lean0_deg = sign * 4.0, .seconds = 20.0 };
        sim_result_t r = run_closed_loop(&o);
        print_sim(sign > 0 ? "shipped defaults, +4 deg" : "shipped defaults, -4 deg", &r);
        CHECK(!r.fell);
        CHECK(fabs(r.final_lean_deg) < 1.0);
    }
}

static void test_closed_loop_sensitivity_is_reported_and_fails_safe(void)
{
    /* SIMULATION ONLY, informational: how fragile the IMU-only loop is.
     * No scenario here is required to stay upright. What IS required
     * (checked inside run_closed_loop) is that every fall ends in a latched
     * tilt fault with the motors off. */
    const struct { const char *label; sim_opts_t o; } cases[] = {
        { "study gains + accel coupling", { .lean0_deg = 4.0, .seconds = 20.0, .tau_s = 0.5,
            .kp = STUDY_KP, .ki = STUDY_KI, .kd = STUDY_KD } },
        { "defaults, trim error +0.5 deg", { .lean0_deg = 4.0, .seconds = 20.0, .trim_error_deg = 0.5 } },
        { "defaults, trim error -1.0 deg", { .lean0_deg = 4.0, .seconds = 20.0, .trim_error_deg = -1.0 } },
        { "defaults, +8 ms sensor delay", { .lean0_deg = 4.0, .seconds = 20.0, .extra_delay_periods = 2 } },
        { "defaults, +8 deg start", { .lean0_deg = 8.0, .seconds = 20.0 } },
    };
    for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
        sim_result_t r = run_closed_loop(&cases[i].o);
        print_sim(cases[i].label, &r);
    }
}

static void test_closed_loop_wrong_motor_direction_trips_tilt(void)
{
    /* SIMULATION ONLY. If the motor direction is configured backwards the
     * loop is positive feedback: it must end in a latched tilt fault with
     * the motors off, not a runaway. */
    sim_opts_t o = { .lean0_deg = 1.0, .invert_motors = true, .seconds = 10.0 };
    sim_result_t r = run_closed_loop(&o);
    print_sim("motor direction inverted", &r);
    CHECK(r.fell);
    CHECK(r.t_fault_s < 2.0);
}

/* ------------------------------------------------------------------- main */

int main(void)
{
    printf("BalanceBot control-core host tests (loop %d Hz, shipped bb_config.h)\n", BB_CFG_LOOP_HZ);

    RUN(test_axis_map_validation);
    RUN(test_axis_map_applies_permutation_and_sign);
    RUN(test_pitch_sign_convention);
    RUN(test_complementary_filter);
    RUN(test_gyro_calibration);
    RUN(test_pid_proportional_and_damping);
    RUN(test_pid_output_limit);
    RUN(test_pid_anti_windup);
    RUN(test_deadband_and_motor_shape);
    RUN(test_command_parser);
    RUN(test_boot_state_is_motors_off);
    RUN(test_shipped_config_keeps_motors_disabled);
    RUN(test_arming_requirements);
    RUN(test_calibration_rejects_motion_and_removes_bias);
    RUN(test_armed_output_direction);
    RUN(test_disarm_command);
    RUN(test_fault_excessive_tilt);
    RUN(test_fault_imu_read_failure);
    RUN(test_fault_imu_stale_and_frozen);
    RUN(test_fault_imu_implausible_data);
    RUN(test_fault_loop_timing);
    RUN(test_invalid_config_locks_out);
    RUN(test_motor_test_pulse);
    RUN(test_parameter_setting);
    RUN(test_closed_loop_reproduces_study_with_ideal_angle);
    RUN(test_closed_loop_shipped_defaults_with_accel_coupling);
    RUN(test_closed_loop_sensitivity_is_reported_and_fails_safe);
    RUN(test_closed_loop_wrong_motor_direction_trips_tilt);

    printf("\n%d checks, %d failed\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}
