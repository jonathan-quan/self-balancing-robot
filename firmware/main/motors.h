/*
 * motors.h - TB6612FNG driver: independent left/right PWM + direction and
 * STBY handling.
 *
 * While BB_CFG_MOTORS_CONFIGURED is 0 (the shipped default) every function
 * here is a no-op and no motor-driver GPIO is ever configured or driven.
 */
#ifndef MOTORS_H
#define MOTORS_H

#include <stdbool.h>

#include "esp_err.h"

#include "bb_ctrl.h"

bool motors_configured(void);

/* Drives STBY and the direction pins low first, then starts PWM at 0 duty.
 * ESP_ERR_INVALID_STATE when motor outputs are not configured. */
esp_err_t motors_init(void);

/* Applies one command from the control core. enable=false puts the driver
 * in standby with every output low. Control task only. */
void motors_apply(const bb_motor_cmd_t *cmd);

/* Forces the driver off using only GPIO writes. Safe from any task; used by
 * the loop watchdog. Outputs stay inhibited until the control task next
 * applies a disabled command. */
void motors_emergency_off(void);

#endif /* MOTORS_H */
