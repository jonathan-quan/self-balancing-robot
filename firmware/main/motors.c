#include "motors.h"

#include <math.h>
#include <stdatomic.h>

#include "driver/gpio.h"
#include "driver/ledc.h"

#include "bb_config.h"

bool motors_configured(void)
{
    return BB_CFG_MOTORS_CONFIGURED;
}

#if BB_CFG_MOTORS_CONFIGURED

#define PWM_MODE        LEDC_LOW_SPEED_MODE
#define PWM_TIMER       LEDC_TIMER_0
#define PWM_CH_LEFT     LEDC_CHANNEL_0
#define PWM_CH_RIGHT    LEDC_CHANNEL_1
#define PWM_DUTY_MAX    ((1u << BB_CFG_PWM_RESOLUTION_BITS) - 1u)

static atomic_bool s_inhibit;
static bool s_ready;

static void direction_pins_low(void)
{
    gpio_set_level(BB_CFG_PIN_LEFT_IN1, 0);
    gpio_set_level(BB_CFG_PIN_LEFT_IN2, 0);
    gpio_set_level(BB_CFG_PIN_RIGHT_IN1, 0);
    gpio_set_level(BB_CFG_PIN_RIGHT_IN2, 0);
}

static void standby(bool active)
{
#if BB_PIN_IS_SET(BB_CFG_PIN_STBY)
    gpio_set_level(BB_CFG_PIN_STBY, active ? 0 : 1);
#else
    (void)active;
#endif
}

static esp_err_t output_low(int pin)
{
    /* Level before direction so the pin never glitches high. */
    esp_err_t err = gpio_set_level(pin, 0);
    if (err == ESP_OK) {
        err = gpio_set_direction(pin, GPIO_MODE_OUTPUT);
    }
    return err;
}

esp_err_t motors_init(void)
{
    esp_err_t err = ESP_OK;
    atomic_store(&s_inhibit, false);

#if BB_PIN_IS_SET(BB_CFG_PIN_STBY)
    err = output_low(BB_CFG_PIN_STBY);
#endif
    const int dir_pins[] = { BB_CFG_PIN_LEFT_IN1, BB_CFG_PIN_LEFT_IN2,
                             BB_CFG_PIN_RIGHT_IN1, BB_CFG_PIN_RIGHT_IN2 };
    for (unsigned i = 0; err == ESP_OK && i < sizeof(dir_pins) / sizeof(dir_pins[0]); i++) {
        err = output_low(dir_pins[i]);
    }
    if (err != ESP_OK) {
        return err;
    }

    ledc_timer_config_t timer = {
        .speed_mode = PWM_MODE,
        .timer_num = PWM_TIMER,
        .duty_resolution = BB_CFG_PWM_RESOLUTION_BITS,
        .freq_hz = BB_CFG_PWM_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    err = ledc_timer_config(&timer);
    if (err != ESP_OK) {
        return err;
    }
    const struct { int pin; ledc_channel_t ch; } pwm[] = {
        { BB_CFG_PIN_LEFT_PWM, PWM_CH_LEFT },
        { BB_CFG_PIN_RIGHT_PWM, PWM_CH_RIGHT },
    };
    for (unsigned i = 0; i < 2; i++) {
        ledc_channel_config_t ch = {
            .gpio_num = pwm[i].pin,
            .speed_mode = PWM_MODE,
            .channel = pwm[i].ch,
            .timer_sel = PWM_TIMER,
            .duty = 0,
            .hpoint = 0,
        };
        err = ledc_channel_config(&ch);
        if (err != ESP_OK) {
            return err;
        }
    }
    s_ready = true;
    return ESP_OK;
}

static void set_side(ledc_channel_t ch, int in1, int in2, float duty)
{
    float mag = fabsf(duty);
    if (!(mag <= 1.0f)) {       /* also catches NaN */
        mag = isnan(mag) ? 0.0f : 1.0f;
    }
    if (mag == 0.0f) {
        gpio_set_level(in1, 0);
        gpio_set_level(in2, 0);
    } else if (duty > 0.0f) {
        gpio_set_level(in2, 0);
        gpio_set_level(in1, 1);
    } else {
        gpio_set_level(in1, 0);
        gpio_set_level(in2, 1);
    }
    ledc_set_duty(PWM_MODE, ch, (uint32_t)lroundf(mag * PWM_DUTY_MAX));
    ledc_update_duty(PWM_MODE, ch);
}

void motors_apply(const bb_motor_cmd_t *cmd)
{
    if (!s_ready) {
        return;
    }
    if (!cmd->enable) {
        standby(true);
        direction_pins_low();
        ledc_set_duty(PWM_MODE, PWM_CH_LEFT, 0);
        ledc_update_duty(PWM_MODE, PWM_CH_LEFT);
        ledc_set_duty(PWM_MODE, PWM_CH_RIGHT, 0);
        ledc_update_duty(PWM_MODE, PWM_CH_RIGHT);
        /* The control task has acknowledged the off state. */
        atomic_store(&s_inhibit, false);
        return;
    }
    if (atomic_load(&s_inhibit)) {
        return;     /* watchdog forced the driver off; stay off */
    }
    set_side(PWM_CH_LEFT, BB_CFG_PIN_LEFT_IN1, BB_CFG_PIN_LEFT_IN2, cmd->left);
    set_side(PWM_CH_RIGHT, BB_CFG_PIN_RIGHT_IN1, BB_CFG_PIN_RIGHT_IN2, cmd->right);
    if (atomic_load(&s_inhibit)) {
        /* Watchdog fired while we were writing: make sure off wins. */
        standby(true);
        direction_pins_low();
        return;
    }
    standby(false);
}

void motors_emergency_off(void)
{
    atomic_store(&s_inhibit, true);
    if (s_ready) {
        standby(true);
        direction_pins_low();
    }
}

#else /* motor outputs not configured: touch nothing */

esp_err_t motors_init(void)
{
    return ESP_ERR_INVALID_STATE;
}

void motors_apply(const bb_motor_cmd_t *cmd)
{
    (void)cmd;
}

void motors_emergency_off(void)
{
}

#endif
