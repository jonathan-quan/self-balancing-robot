/*
 * control_task.h - the fixed-rate control task and its thread-safe
 * interface to the console task.
 *
 * All controller state is owned by the control task. Other tasks send
 * commands through a queue and read a per-tick snapshot; nothing else
 * touches the controller or the motor driver (except the loop watchdog,
 * which can only force the driver off).
 */
#ifndef CONTROL_TASK_H
#define CONTROL_TASK_H

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

#include "bb_cmd.h"
#include "bb_ctrl.h"

typedef struct {
    bb_ctrl_t ctrl;             /* copy of the controller after the last tick */
    int64_t now_us;
    bool imu_ready;             /* bus + chip configured successfully */
    uint8_t whoami;
    esp_err_t imu_err;          /* last configure error, ESP_OK when ready */
    uint32_t watchdog_trips;
} control_snapshot_t;

typedef struct {
    bb_err_t err;               /* controller result */
    esp_err_t hw_err;           /* ESP_OK unless a hardware step failed */
} control_reply_t;

/* Initialises the motor driver (if configured) and the IMU (if its pins are
 * assigned), then starts the timer and the control task. */
void control_task_start(void);

/* Executes a controller command in the control task and waits for the
 * result. Returns false if the control task did not answer in time. */
bool control_send(const bb_cmd_t *cmd, control_reply_t *reply);

/* Latest snapshot; false until the first control tick has run. */
bool control_get_snapshot(control_snapshot_t *out);

#endif /* CONTROL_TASK_H */
