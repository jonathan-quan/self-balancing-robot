/*
 * console.c - line-oriented serial console and telemetry on the IDF console
 * (native USB Serial/JTAG on the ESP32-C3 SuperMini; UART0 also works).
 *
 * Output conventions
 *   "# ..."   human-readable replies and event notices
 *   "$T,..."  telemetry records (CSV, see print_telemetry and the README)
 */
#include "console.h"

#include <math.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "bb_cmd.h"
#include "bb_config.h"
#include "control_task.h"
#include "motors.h"
#include "mpu6050.h"

#define CONSOLE_TASK_PRIO   5
#define CONSOLE_TASK_STACK  6144
#define CONSOLE_LINE_MAX            80

static control_snapshot_t s_snap;
static float s_tel_hz = BB_CFG_TELEMETRY_DEFAULT_HZ;

static void print_help(void)
{
    puts("# BalanceBot Simple v3 firmware - commands (Enter on an empty line = stop)");
    puts("#   help | ?            this text");
    puts("#   status | s          state, faults, sensor, loop timing");
    puts("#   cal                 re-init IMU and calibrate gyro (robot must be still)");
    puts("#   arm                 start balancing (needs READY, near trim, motors configured)");
    puts("#   stop | disarm | x   motors off now (also aborts cal/test)");
    puts("#   clear               clear a latched fault (never re-arms)");
    puts("#   zero                set trim to the current pitch (disarmed, calibrated)");
    puts("#   get                 list tunable parameters");
    puts("#   set <name> <value>  change a parameter (not saved across reset)");
    puts("#   tel <hz>            telemetry rate, 0 = off");
    puts("#   test <l|r|b> <duty> [ms]  open-loop motor pulse for direction checks");
    puts("# telemetry: $T,ms,state,faults_hex,pitch_deg,rate_dps,u,left,right,dt_us");
}

static void print_params(const bb_ctrl_t *c)
{
    for (unsigned i = 0; i < bb_param_count(); i++) {
        const bb_param_info_t *info = bb_param_info(i);
        float v = 0.0f;
        bb_ctrl_get_param(c, info->name, &v);
        printf("#   %-9s = %-10.5g [%g .. %g]%s  %s\n", info->name, (double)v,
               (double)info->min, (double)info->max, info->live ? "" : " (disarmed only)",
               info->help);
    }
}

static void print_status(void)
{
    if (!control_get_snapshot(&s_snap)) {
        puts("# control task has not run yet");
        return;
    }
    const bb_ctrl_t *c = &s_snap.ctrl;
    char faults[80];
    bb_fault_names(c->faults, faults, sizeof(faults));

    printf("# state=%s faults=%s calibrated=%d cal=%s\n", bb_state_name(c->state), faults,
           c->calibrated, bb_cal_result_name(c->cal_result));
    if (!mpu6050_pins_assigned()) {
        puts("# imu: I2C pins UNASSIGNED in bb_config.h");
    } else if (!s_snap.imu_ready) {
        printf("# imu: NOT READY (%s, WHO_AM_I=0x%02X, expected 0x%02X)\n",
               esp_err_to_name(s_snap.imu_err), s_snap.whoami, BB_CFG_MPU_WHOAMI_EXPECT);
    } else {
        printf("# imu: ready WHO_AM_I=0x%02X healthy=%d read_failures=%u\n", s_snap.whoami,
               bb_ctrl_imu_healthy(c), (unsigned)c->fail_total);
    }
    printf("# pitch=%.2f deg (accel-only %.2f) rate=%.2f dps trim=%.2f%s\n",
           (double)c->pitch_deg, (double)c->accel_pitch_deg, (double)c->rate_dps,
           (double)c->params.trim_deg,
           c->calibrated ? "" : "  [gyro bias uncalibrated: pitch may be offset]");
    printf("# body accel g: x=%.3f y=%.3f z=%.3f | gyro dps: x=%.2f y=%.2f z=%.2f\n",
           (double)c->body.accel_g[0], (double)c->body.accel_g[1], (double)c->body.accel_g[2],
           (double)c->body.gyro_dps[0], (double)c->body.gyro_dps[1], (double)c->body.gyro_dps[2]);
    printf("# gyro bias dps: x=%.3f y=%.3f z=%.3f\n", (double)c->gyro_bias_dps[0],
           (double)c->gyro_bias_dps[1], (double)c->gyro_bias_dps[2]);
    printf("# motors: %s enable=%d u=%.3f left=%.3f right=%.3f\n",
           motors_configured() ? "configured" : "DISABLED BY CONFIG", c->out.enable,
           (double)c->u, (double)c->out.left, (double)c->out.right);
    printf("# loop: target=%u us last=%u us max=%u us overruns=%u watchdog_trips=%u\n",
           (unsigned)c->cfg.loop_period_us, (unsigned)c->dt_us, (unsigned)c->dt_max_us,
           (unsigned)c->overrun_count, (unsigned)s_snap.watchdog_trips);
}

static void print_telemetry(void)
{
    const bb_ctrl_t *c = &s_snap.ctrl;
    printf("$T,%lld,%s,%02X,%.2f,%.2f,%.3f,%.3f,%.3f,%u\n", (long long)(s_snap.now_us / 1000),
           bb_state_name(c->state), (unsigned)c->faults, (double)c->pitch_deg,
           (double)c->rate_dps, (double)c->u, (double)c->out.left, (double)c->out.right,
           (unsigned)c->dt_us);
}

static void send_and_report(const bb_cmd_t *cmd, const char *what)
{
    control_reply_t reply;
    if (!control_send(cmd, &reply)) {
        printf("# ERROR %s: control task did not respond\n", what);
        return;
    }
    if (reply.err == BB_OK) {
        printf("# ok %s\n", what);
    } else if (reply.hw_err != ESP_OK) {
        printf("# ERROR %s: %s (%s)\n", what, bb_err_name(reply.err),
               mpu6050_pins_assigned() ? esp_err_to_name(reply.hw_err)
                                       : "I2C pins unassigned in bb_config.h");
    } else {
        printf("# ERROR %s: %s\n", what, bb_err_name(reply.err));
    }
}

static void handle_line(const char *line)
{
    bb_cmd_t cmd;
    bb_cmd_parse(line, &cmd);

    switch (cmd.type) {
    case BB_CMD_EMPTY:
    case BB_CMD_STOP:
        send_and_report(&cmd, "stop (motors off)");
        break;
    case BB_CMD_HELP:
        print_help();
        break;
    case BB_CMD_STATUS:
        print_status();
        break;
    case BB_CMD_GET:
        if (control_get_snapshot(&s_snap)) {
            print_params(&s_snap.ctrl);
        }
        break;
    case BB_CMD_CAL:
        puts("# calibrating: keep the robot completely still...");
        send_and_report(&cmd, "cal started");
        break;
    case BB_CMD_ARM:
        send_and_report(&cmd, "arm");
        break;
    case BB_CMD_CLEAR:
        send_and_report(&cmd, "clear");
        break;
    case BB_CMD_ZERO:
        send_and_report(&cmd, "zero (trim := current pitch)");
        break;
    case BB_CMD_SET:
        send_and_report(&cmd, cmd.name);
        break;
    case BB_CMD_TEST:
        send_and_report(&cmd, "test pulse");
        break;
    case BB_CMD_TEL:
        if (cmd.value > BB_CFG_TELEMETRY_MAX_HZ) {
            printf("# ERROR tel: max %d Hz\n", BB_CFG_TELEMETRY_MAX_HZ);
        } else {
            s_tel_hz = cmd.value;
            printf("# ok tel %g Hz\n", (double)s_tel_hz);
        }
        break;
    case BB_CMD_BAD_ARGS:
        puts("# ERROR bad arguments (try `help`)");
        break;
    case BB_CMD_UNKNOWN:
    default:
        puts("# ERROR unknown command (try `help`)");
        break;
    }
}

/* Prints a notice whenever the controller changes state on its own, so a
 * fault or a finished calibration is visible without polling `status`. */
static void report_transitions(void)
{
    static bool have_prev;
    static bb_state_t prev_state;
    static uint32_t prev_faults;
    const bb_ctrl_t *c = &s_snap.ctrl;

    if (have_prev && (c->state != prev_state || c->faults != prev_faults)) {
        char faults[80];
        bb_fault_names(c->faults, faults, sizeof(faults));
        printf("# state %s -> %s faults=%s\n", bb_state_name(prev_state),
               bb_state_name(c->state), faults);
        if (prev_state == BB_STATE_CALIBRATING) {
            printf("# calibration %s", bb_cal_result_name(c->cal_result));
            if (c->cal_result == BB_CAL_OK) {
                printf(": gyro bias dps x=%.3f y=%.3f z=%.3f, pitch=%.2f deg",
                       (double)c->gyro_bias_dps[0], (double)c->gyro_bias_dps[1],
                       (double)c->gyro_bias_dps[2], (double)c->pitch_deg);
            }
            putchar('\n');
        }
        if (c->state == BB_STATE_FAULT) {
            puts("# MOTORS OFF. Fault is latched: fix the cause, then `clear` (and `cal` if "
                 "the IMU was involved). It will not re-arm by itself.");
        }
    }
    prev_state = c->state;
    prev_faults = c->faults;
    have_prev = true;
}

static void console_task(void *arg)
{
    (void)arg;
    char line[CONSOLE_LINE_MAX];
    size_t len = 0;
    bool last_was_cr = false;
    int64_t next_tel_us = 0;

    print_help();
    if (!motors_configured()) {
        puts("# NOTE motor outputs are disabled by bb_config.h (provisional configuration).");
    }

    for (;;) {
        /* stdin on the IDF console is non-blocking: read() returns at once
         * when no key is waiting. Take one byte, or sleep a tick. */
        uint8_t ch;
        int n = (int)read(STDIN_FILENO, &ch, 1);
        if (n != 1) {
            vTaskDelay(pdMS_TO_TICKS(10));
        } else {
            if (ch == '\r' || ch == '\n') {
                if (ch == '\n' && last_was_cr) {
                    last_was_cr = false;    /* swallow the LF of CRLF */
                } else {
                    last_was_cr = ch == '\r';
                    putchar('\n');
                    line[len] = '\0';
                    handle_line(line);
                    len = 0;
                }
            } else {
                last_was_cr = false;
                if (ch == 0x08 || ch == 0x7F) {
                    if (len > 0) {
                        len--;
                        fputs("\b \b", stdout);
                    }
                } else if (ch >= 0x20 && ch < 0x7F && len < CONSOLE_LINE_MAX - 1) {
                    line[len++] = (char)ch;
                    putchar(ch);
                }
            }
            fflush(stdout);
        }

        if (!control_get_snapshot(&s_snap)) {
            continue;
        }
        report_transitions();
        int64_t now = esp_timer_get_time();
        if (s_tel_hz > 0.0f && now >= next_tel_us) {
            print_telemetry();
            next_tel_us = now + (int64_t)(1e6f / s_tel_hz);
        }
        fflush(stdout);
    }
}

void console_start(void)
{
    setvbuf(stdout, NULL, _IOLBF, 0);
    BaseType_t ok = xTaskCreatePinnedToCore(console_task, "console", CONSOLE_TASK_STACK, NULL,
                                            CONSOLE_TASK_PRIO, NULL, 0);
    configASSERT(ok == pdPASS);
}
