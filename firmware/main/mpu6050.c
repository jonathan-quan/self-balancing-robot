#include "mpu6050.h"

#include "driver/i2c_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "bb_config.h"

#define REG_SMPLRT_DIV      0x19
#define REG_CONFIG          0x1A
#define REG_GYRO_CONFIG     0x1B
#define REG_ACCEL_CONFIG    0x1C
#define REG_ACCEL_XOUT_H    0x3B
#define REG_PWR_MGMT_1      0x6B
#define REG_WHO_AM_I        0x75

#define PWR_DEVICE_RESET    0x80
#define PWR_CLKSEL_PLL_XG   0x01

#if BB_CFG_I2C_PINS_ASSIGNED
static i2c_master_bus_handle_t s_bus;
#endif
static i2c_master_dev_handle_t s_dev;

bool mpu6050_pins_assigned(void)
{
    return BB_CFG_I2C_PINS_ASSIGNED;
}

esp_err_t mpu6050_bus_init(void)
{
#if BB_CFG_I2C_PINS_ASSIGNED
    if (s_dev) {
        return ESP_OK;
    }
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = BB_CFG_I2C_PORT,
        .sda_io_num = BB_CFG_PIN_I2C_SDA,
        .scl_io_num = BB_CFG_PIN_I2C_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = BB_CFG_I2C_INTERNAL_PULLUPS,
    };
    esp_err_t err = i2c_new_master_bus(&bus_cfg, &s_bus);
    if (err != ESP_OK) {
        return err;
    }
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = BB_CFG_MPU_ADDR,
        .scl_speed_hz = BB_CFG_I2C_FREQ_HZ,
    };
    err = i2c_master_bus_add_device(s_bus, &dev_cfg, &s_dev);
    if (err != ESP_OK) {
        i2c_del_master_bus(s_bus);
        s_bus = NULL;
        s_dev = NULL;
    }
    return err;
#else
    return ESP_ERR_INVALID_STATE;
#endif
}

static esp_err_t write_reg(uint8_t reg, uint8_t value)
{
    uint8_t buf[2] = { reg, value };
    return i2c_master_transmit(s_dev, buf, sizeof(buf), 20);
}

static esp_err_t read_regs(uint8_t reg, uint8_t *data, size_t len, int timeout_ms)
{
    return i2c_master_transmit_receive(s_dev, &reg, 1, data, len, timeout_ms);
}

static esp_err_t write_verify(uint8_t reg, uint8_t value)
{
    uint8_t back = 0;
    esp_err_t err = write_reg(reg, value);
    if (err == ESP_OK) {
        err = read_regs(reg, &back, 1, 20);
    }
    if (err == ESP_OK && back != value) {
        err = ESP_ERR_INVALID_RESPONSE;
    }
    return err;
}

esp_err_t mpu6050_configure(uint8_t *whoami)
{
    uint8_t id = 0xFF;
    if (whoami) {
        *whoami = 0xFF;
    }
    if (!s_dev) {
        return ESP_ERR_INVALID_STATE;
    }
    /* Full reset so a chip that browned out or was left in an odd state
     * always ends up with exactly the configuration below. */
    esp_err_t err = write_reg(REG_PWR_MGMT_1, PWR_DEVICE_RESET);
    if (err != ESP_OK) {
        return err;
    }
    vTaskDelay(pdMS_TO_TICKS(100));
    err = read_regs(REG_WHO_AM_I, &id, 1, 20);
    if (err != ESP_OK) {
        return err;
    }
    if (whoami) {
        *whoami = id;
    }
    if (id != BB_CFG_MPU_WHOAMI_EXPECT) {
        return ESP_ERR_NOT_SUPPORTED;
    }
    err = write_verify(REG_PWR_MGMT_1, PWR_CLKSEL_PLL_XG);     /* wake, gyro PLL */
    if (err != ESP_OK) {
        return err;
    }
    vTaskDelay(pdMS_TO_TICKS(50));
    if ((err = write_verify(REG_SMPLRT_DIV, 0)) != ESP_OK ||   /* 1 kHz with DLPF on */
        (err = write_verify(REG_CONFIG, BB_CFG_MPU_DLPF_CFG & 0x07)) != ESP_OK ||
        (err = write_verify(REG_GYRO_CONFIG, (BB_CFG_MPU_GYRO_FS_SEL & 0x03) << 3)) != ESP_OK ||
        (err = write_verify(REG_ACCEL_CONFIG, (BB_CFG_MPU_ACCEL_FS_SEL & 0x03) << 3)) != ESP_OK) {
        return err;
    }
    return ESP_OK;
}

esp_err_t mpu6050_read(bb_imu_raw_t *out)
{
    uint8_t b[14];
    if (!s_dev) {
        return ESP_ERR_INVALID_STATE;
    }
    esp_err_t err = read_regs(REG_ACCEL_XOUT_H, b, sizeof(b), BB_CFG_I2C_TIMEOUT_MS);
    if (err != ESP_OK) {
        return err;
    }
    out->accel[0] = (int16_t)((b[0] << 8) | b[1]);
    out->accel[1] = (int16_t)((b[2] << 8) | b[3]);
    out->accel[2] = (int16_t)((b[4] << 8) | b[5]);
    out->temp = (int16_t)((b[6] << 8) | b[7]);
    out->gyro[0] = (int16_t)((b[8] << 8) | b[9]);
    out->gyro[1] = (int16_t)((b[10] << 8) | b[11]);
    out->gyro[2] = (int16_t)((b[12] << 8) | b[13]);
    return ESP_OK;
}
