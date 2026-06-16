/*
 * BalanceBot Simple v3 - two-wheel self-balancing robot firmware.
 * ESP32 + MPU6050 + TB6612FNG + 2x TT gear motors, no wheel encoders.
 *
 * Boot behaviour: motors are always off after reset. Balancing only starts
 * after an explicit `cal` followed by an explicit `arm` on the serial
 * console, and never restarts by itself after a fault or a reset.
 */
#include "esp_log.h"

#include "console.h"
#include "control_task.h"

void app_main(void)
{
    ESP_LOGI("main", "BalanceBot Simple v3 firmware starting; motors off");
    control_task_start();
    console_start();
}
