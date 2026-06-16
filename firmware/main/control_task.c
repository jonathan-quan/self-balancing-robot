#include "control_task.h"

#include <stdatomic.h>
#include <string.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "bb_config.h"
#include "bb_config_load.h"
#include "motors.h"
#include "mpu6050.h"

static const char *TAG = "control";

#define CONTROL_TASK_PRIO   20      /* below esp_timer (22), above everything else here */
#define CONTROL_TASK_STACK  6144
/* The ESP32-C3 has one core; on dual-core chips keep the loop off core 0. */
#define CONTROL_TASK_CORE   (portNUM_PROCESSORS > 1 ? 1 : 0)

typedef struct {
    bb_cmd_t cmd;
} control_request_t;

static TaskHandle_t s_task;
static QueueHandle_t s_requests;    /* console -> control */
static QueueHandle_t s_replies;     /* control -> console */
static QueueHandle_t s_snapshot;    /* length 1, overwritten every tick */
static SemaphoreHandle_t s_send_lock;

static atomic_uint s_pending_ticks;
static atomic_bool s_watchdog_tripped;
static atomic_uint s_watchdog_trips;

static bb_ctrl_t s_ctrl;
static bool s_imu_ready;
static uint8_t s_whoami = 0xFF;
static esp_err_t s_imu_err = ESP_ERR_INVALID_STATE;

/* Runs in the esp_timer task, independent of the control task. If the
 * control task stops servicing ticks, the driver is forced off from here. */
static void tick_cb(void *arg)
{
    (void)arg;
    unsigned pending = atomic_fetch_add(&s_pending_ticks, 1) + 1;
    if (pending > BB_CFG_LOOP_WATCHDOG_TICKS) {
        motors_emergency_off();
        if (!atomic_exchange(&s_watchdog_tripped, true)) {
            atomic_fetch_add(&s_watchdog_trips, 1);
        }
    }
    xTaskNotifyGive(s_task);
}

static void imu_configure(void)
{
    if (!mpu6050_pins_assigned()) {
        s_imu_ready = false;
        s_imu_err = ESP_ERR_INVALID_STATE;
        return;
    }
    s_imu_err = mpu6050_bus_init();
    if (s_imu_err == ESP_OK) {
        s_imu_err = mpu6050_configure(&s_whoami);
    }
    s_imu_ready = s_imu_err == ESP_OK;
}

static void handle_request(const control_request_t *req, int64_t now_us)
{
    control_reply_t reply = { .err = BB_OK, .hw_err = ESP_OK };
    const bb_cmd_t *cmd = &req->cmd;

    switch (cmd->type) {
    case BB_CMD_CAL:
        if (s_ctrl.state != BB_STATE_IDLE && s_ctrl.state != BB_STATE_READY) {
            /* Never re-initialise the sensor under a running controller. */
            reply.err = bb_ctrl_start_calibration(&s_ctrl);
            break;
        }
        /* Motors are off here, so blocking ~150 ms to reset and reconfigure
         * the chip is harmless. It guarantees the ranges match bb_config.h
         * even if the sensor lost power since boot. */
        imu_configure();
        atomic_store(&s_pending_ticks, 0);
        atomic_store(&s_watchdog_tripped, false);
        bb_ctrl_resync_timing(&s_ctrl);
        if (!s_imu_ready) {
            reply.err = BB_ERR_IMU_INVALID;
            reply.hw_err = s_imu_err;
            break;
        }
        reply.err = bb_ctrl_start_calibration(&s_ctrl);
        break;
    case BB_CMD_ARM:
        reply.err = bb_ctrl_arm(&s_ctrl);
        break;
    case BB_CMD_EMPTY:
    case BB_CMD_STOP:
        bb_ctrl_stop(&s_ctrl);
        break;
    case BB_CMD_CLEAR:
        reply.err = bb_ctrl_clear(&s_ctrl);
        break;
    case BB_CMD_ZERO:
        reply.err = bb_ctrl_zero_trim(&s_ctrl);
        break;
    case BB_CMD_SET:
        reply.err = bb_ctrl_set_param(&s_ctrl, cmd->name, cmd->value);
        break;
    case BB_CMD_TEST:
        reply.err = bb_ctrl_motor_test(
            &s_ctrl, cmd->side, cmd->value,
            cmd->duration_ms ? cmd->duration_ms : BB_CFG_TEST_DEFAULT_MS, now_us);
        break;
    default:
        break;      /* console-only commands never reach this task */
    }
    xQueueOverwrite(s_replies, &reply);
}

static void control_task(void *arg)
{
    (void)arg;
    bb_motor_cmd_t motor = { .enable = false };
    static control_snapshot_t snap;     /* too large for the stack every tick */

    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        atomic_store(&s_pending_ticks, 0);

        bb_step_in_t in = { .now_us = esp_timer_get_time() };
        in.watchdog_tripped = atomic_exchange(&s_watchdog_tripped, false);

        control_request_t req;
        while (xQueueReceive(s_requests, &req, 0) == pdTRUE) {
            handle_request(&req, in.now_us);
            /* A request may have blocked (sensor re-init); use a fresh time. */
            in.now_us = esp_timer_get_time();
        }

        in.imu_read_ok = s_imu_ready && mpu6050_read(&in.raw) == ESP_OK;

        bb_ctrl_step(&s_ctrl, &in, &motor);
        motors_apply(&motor);

        snap.ctrl = s_ctrl;
        snap.now_us = in.now_us;
        snap.imu_ready = s_imu_ready;
        snap.whoami = s_whoami;
        snap.imu_err = s_imu_err;
        snap.watchdog_trips = atomic_load(&s_watchdog_trips);
        xQueueOverwrite(s_snapshot, &snap);
    }
}

void control_task_start(void)
{
    /* Motor driver first: get STBY and the direction pins low as early as
     * possible. With outputs unconfigured this does nothing at all. */
    if (motors_configured()) {
        ESP_ERROR_CHECK(motors_init());
        bb_motor_cmd_t off = { .enable = false };
        motors_apply(&off);
        ESP_LOGW(TAG, "motor outputs CONFIGURED; driver held in standby until `arm`/`test`");
    } else {
        ESP_LOGW(TAG, "motor outputs DISABLED by configuration; no motor pin is driven");
    }

    bb_ctrl_config_t cfg = bb_config_load();
    bb_params_t params = bb_params_load();
    bb_ctrl_init(&s_ctrl, &cfg, &params);
    if (s_ctrl.faults & BB_FAULT_CONFIG) {
        ESP_LOGE(TAG, "invalid configuration (axis map / thresholds); controller locked out");
    }

    imu_configure();
    if (!mpu6050_pins_assigned()) {
        ESP_LOGW(TAG, "I2C pins unassigned in bb_config.h; IMU not started");
    } else if (!s_imu_ready) {
        ESP_LOGE(TAG, "MPU6050 init failed: %s (WHO_AM_I=0x%02X, expected 0x%02X)",
                 esp_err_to_name(s_imu_err), s_whoami, BB_CFG_MPU_WHOAMI_EXPECT);
    } else {
        ESP_LOGI(TAG, "MPU6050 ready (WHO_AM_I=0x%02X)", s_whoami);
    }

    s_requests = xQueueCreate(4, sizeof(control_request_t));
    s_replies = xQueueCreate(1, sizeof(control_reply_t));
    s_snapshot = xQueueCreate(1, sizeof(control_snapshot_t));
    s_send_lock = xSemaphoreCreateMutex();
    configASSERT(s_requests && s_replies && s_snapshot && s_send_lock);

    BaseType_t ok = xTaskCreatePinnedToCore(control_task, "control", CONTROL_TASK_STACK, NULL,
                                            CONTROL_TASK_PRIO, &s_task, CONTROL_TASK_CORE);
    configASSERT(ok == pdPASS);

    const esp_timer_create_args_t timer_args = {
        .callback = tick_cb,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "bb_tick",
        .skip_unhandled_events = true,
    };
    esp_timer_handle_t timer;
    ESP_ERROR_CHECK(esp_timer_create(&timer_args, &timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(timer, 1000000u / BB_CFG_LOOP_HZ));
}

bool control_send(const bb_cmd_t *cmd, control_reply_t *reply)
{
    control_request_t req = { .cmd = *cmd };
    bool ok = false;

    xSemaphoreTake(s_send_lock, portMAX_DELAY);
    xQueueReset(s_replies);
    if (xQueueSend(s_requests, &req, pdMS_TO_TICKS(100)) == pdTRUE) {
        /* `cal` blocks the control task for the sensor reset. */
        ok = xQueueReceive(s_replies, reply, pdMS_TO_TICKS(1000)) == pdTRUE;
    }
    xSemaphoreGive(s_send_lock);
    return ok;
}

bool control_get_snapshot(control_snapshot_t *out)
{
    return xQueuePeek(s_snapshot, out, 0) == pdTRUE;
}
