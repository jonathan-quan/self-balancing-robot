/*
 * mpu6050.h - minimal MPU6050 driver on the ESP-IDF i2c_master API.
 */
#ifndef MPU6050_H
#define MPU6050_H

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

#include "bb_imu.h"

/* True when both I2C pins are assigned in bb_config.h. */
bool mpu6050_pins_assigned(void);

/* Creates the I2C bus and device handle. ESP_ERR_INVALID_STATE if the I2C
 * pins are unassigned. */
esp_err_t mpu6050_bus_init(void);

/* Resets the chip, checks WHO_AM_I, writes the ranges/filter from
 * bb_config.h and reads them back. Blocks for ~150 ms. *whoami receives the
 * identity byte when it could be read (else 0xFF).
 *   ESP_ERR_NOT_SUPPORTED  WHO_AM_I differs from BB_CFG_MPU_WHOAMI_EXPECT
 *   ESP_ERR_INVALID_RESPONSE  a register did not read back as written */
esp_err_t mpu6050_configure(uint8_t *whoami);

/* One burst read of accel, temperature and gyro (14 bytes). */
esp_err_t mpu6050_read(bb_imu_raw_t *out);

#endif /* MPU6050_H */
