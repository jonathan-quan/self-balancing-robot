/*
 * bb_config.h - central configuration for the BalanceBot Simple v3 firmware.
 *
 * Everything that depends on YOUR wiring, board, sensor mounting or tuning
 * lives in this one file. Plain macros only (no ESP-IDF includes) so the host
 * tests compile against exactly the same values.
 *
 * Target board: ESP32-C3 SuperMini (native USB console), as stated by the
 * owner. Nothing here has been run on the real robot yet.
 *
 * STATUS OF THE VALUES BELOW
 *   - GPIO assignments: the INTENDED wiring agreed for this project. No
 *     earlier wiring documentation existed, and the map has not been checked
 *     against a wired robot. Wire to it (README), or change it to match.
 *   - Sensor orientation: PROVISIONAL (identity). Must be checked in
 *     commissioning stage 1 (README).
 *   - Gains and trim: from simulation only, NOT validated on hardware.
 *   - Motor outputs stay electrically disabled until
 *     BB_CFG_MOTOR_OUTPUT_ENABLE is set to 1 AND every motor pin is assigned.
 */
#ifndef BB_CONFIG_H
#define BB_CONFIG_H

#define BB_PIN_UNASSIGNED (-1)

/* Sections 1 and 2 are wrapped in #ifndef so a board header can replace them
 * for a trial build without editing this file:
 *   idf.py -DBB_CONFIG_OVERRIDE=config_examples/board_override_example.h build
 * For permanent changes, edit the values below instead. */

/* ------------------------------------------------------------------------
 * 1. Hardware confirmation gate
 * ------------------------------------------------------------------------
 * Leave at 0 until the pins below match your actual wiring and
 * commissioning stage 1 (IMU checks, motors disconnected) has passed.
 * While 0, the firmware never configures or drives any motor-driver pin and
 * the `arm` and `test` commands are refused.
 */
#ifndef BB_CFG_MOTOR_OUTPUT_ENABLE
#define BB_CFG_MOTOR_OUTPUT_ENABLE      0
#endif

/* ------------------------------------------------------------------------
 * 2. GPIO assignments (ESP32-C3 GPIO numbers, BB_PIN_UNASSIGNED = not wired)
 * ------------------------------------------------------------------------
 * ESP32-C3 constraints, enforced at build time:
 *   - GPIO 11-17 are the SPI flash / its supply: never usable.
 *   - GPIO 18/19 are the native USB port (this firmware's console).
 *   - Only GPIO 0-10, 20 and 21 remain.
 * Strapping pins: GPIO 2, 8 and 9 must be HIGH (or floating high) at reset
 * for a normal boot, so they suit I2C (pulled up) and must not carry
 * anything that needs a pull-down, such as STBY. On the SuperMini GPIO 8
 * also drives the on-board LED and GPIO 9 is the BOOT button.
 */
#ifndef BB_CFG_PIN_I2C_SDA
#define BB_CFG_PIN_I2C_SDA              8       /* MPU6050 SDA */
#endif
#ifndef BB_CFG_PIN_I2C_SCL
#define BB_CFG_PIN_I2C_SCL              9       /* MPU6050 SCL */
#endif

/* TB6612: "left"/"right" are the robot's left (-X) and right (+X) wheels.
 * Intended wiring: channel A (PWMA/AIN1/AIN2, AO1/AO2) drives the LEFT
 * motor, channel B the RIGHT motor. */
#ifndef BB_CFG_PIN_LEFT_PWM
#define BB_CFG_PIN_LEFT_PWM             0       /* TB6612 PWMA */
#endif
#ifndef BB_CFG_PIN_LEFT_IN1
#define BB_CFG_PIN_LEFT_IN1             1       /* TB6612 AIN1 */
#endif
#ifndef BB_CFG_PIN_LEFT_IN2
#define BB_CFG_PIN_LEFT_IN2             3       /* TB6612 AIN2 */
#endif
#ifndef BB_CFG_PIN_RIGHT_PWM
#define BB_CFG_PIN_RIGHT_PWM            4       /* TB6612 PWMB */
#endif
#ifndef BB_CFG_PIN_RIGHT_IN1
#define BB_CFG_PIN_RIGHT_IN1            5       /* TB6612 BIN1 */
#endif
#ifndef BB_CFG_PIN_RIGHT_IN2
#define BB_CFG_PIN_RIGHT_IN2            6       /* TB6612 BIN2 */
#endif
/* STBY on a GPIO, with an external ~10k pull-down to GND so the driver is
 * off while the ESP32 boots or is in reset. Set to BB_PIN_UNASSIGNED only if
 * STBY is hard-wired high; the firmware then relies on PWM=0, IN1=IN2=low. */
#ifndef BB_CFG_PIN_STBY
#define BB_CFG_PIN_STBY                 7       /* TB6612 STBY */
#endif

/* ------------------------------------------------------------------------
 * 3. I2C / MPU6050
 * ------------------------------------------------------------------------ */
#define BB_CFG_I2C_PORT                 0
#define BB_CFG_I2C_FREQ_HZ              400000
#define BB_CFG_I2C_TIMEOUT_MS           3       /* per transfer, < loop period */
#define BB_CFG_I2C_INTERNAL_PULLUPS     1       /* weak; breakout pull-ups still expected */
#define BB_CFG_MPU_ADDR                 0x68    /* 0x69 if AD0 is tied high */
#define BB_CFG_MPU_WHOAMI_EXPECT        0x68    /* genuine MPU6050; clones differ */
/* Digital low-pass filter (register 0x1A). 2 = ~94/98 Hz, ~3 ms delay;
 * 3 = ~44/42 Hz, ~4.9 ms delay. The simulation is sensitive to delay. */
#define BB_CFG_MPU_DLPF_CFG             2
/* Full-scale ranges. Change the register value and LSB scale together. */
#define BB_CFG_MPU_GYRO_FS_SEL          1       /* 0:250 1:500 2:1000 3:2000 dps */
#define BB_CFG_MPU_GYRO_LSB_PER_DPS     65.5f
#define BB_CFG_MPU_ACCEL_FS_SEL         1       /* 0:2 1:4 2:8 3:16 g */
#define BB_CFG_MPU_ACCEL_LSB_PER_G      8192.0f

/* ------------------------------------------------------------------------
 * 4. Sensor orientation (see "Axis conventions" in the README)
 * ------------------------------------------------------------------------
 * Robot body frame, same as the CAD: +X = toward the RIGHT wheel (shaft
 * axis), +Y = FRONT (embossed "+Y" on the chassis), +Z = UP.
 *
 * For each body axis give the MPU6050 chip axis that points along it
 * (0 = chip X, 1 = chip Y, 2 = chip Z) and its sign. The mapping must be a
 * proper rotation (right-handed); the firmware refuses to run otherwise.
 *
 * PROVISIONAL: identity. On the v3 chassis the IMU board sits flat against
 * the vertical back web, so the real mapping is almost certainly different.
 */
#define BB_CFG_IMU_BODY_X_AXIS          0
#define BB_CFG_IMU_BODY_X_SIGN          (+1)
#define BB_CFG_IMU_BODY_Y_AXIS          1
#define BB_CFG_IMU_BODY_Y_SIGN          (+1)
#define BB_CFG_IMU_BODY_Z_AXIS          2
#define BB_CFG_IMU_BODY_Z_SIGN          (+1)

/* ------------------------------------------------------------------------
 * 5. Motor directions and PWM
 * ------------------------------------------------------------------------
 * After the direction check (commissioning stage 2) a positive command must
 * roll that wheel so the robot drives toward +Y (front). Flip here, or at
 * runtime with `set linv 1` / `set rinv 1`, instead of swapping wires.
 */
#define BB_CFG_MOTOR_LEFT_INVERT        0
#define BB_CFG_MOTOR_RIGHT_INVERT       0
#define BB_CFG_PWM_FREQ_HZ              20000   /* TB6612 max 100 kHz */
#define BB_CFG_PWM_RESOLUTION_BITS      10      /* 80 MHz / 20 kHz allows <= 11 */

/* ------------------------------------------------------------------------
 * 6. Control loop timing
 * ------------------------------------------------------------------------ */
#define BB_CFG_LOOP_HZ                  250     /* same rate as the simulation */
/* A measured period above this counts as an overrun ... */
#define BB_CFG_LOOP_OVERRUN_US          6000
/* ... and this many consecutive overruns while armed is a timing fault. */
#define BB_CFG_LOOP_OVERRUN_MAX_CONSEC  2
/* A single period above this while armed is an immediate timing fault. */
#define BB_CFG_LOOP_HARD_LIMIT_US       12000
/* Independent watchdog in the timer task: control ticks left unserviced
 * before the motor driver is forced off from outside the control task. */
#define BB_CFG_LOOP_WATCHDOG_TICKS      5

/* ------------------------------------------------------------------------
 * 7. Estimator and calibration
 * ------------------------------------------------------------------------ */
#define BB_CFG_FILTER_TAU_S             1.0f    /* complementary filter time constant */
/* Accelerometer only corrects the angle while |a| is within this window. */
#define BB_CFG_ACCEL_TRUST_MIN_G        0.80f
#define BB_CFG_ACCEL_TRUST_MAX_G        1.20f
#define BB_CFG_CAL_SAMPLES              500     /* 2 s at 250 Hz */
#define BB_CFG_CAL_GYRO_MAX_SPREAD_DPS  3.0f    /* max-min per axis while "stationary" */
#define BB_CFG_CAL_ACCEL_MAX_SPREAD_G   0.08f
#define BB_CFG_CAL_ACCEL_NORM_TOL_G     0.12f   /* |mean a| must be 1 g +/- this */
#define BB_CFG_CAL_MAX_BIAS_DPS         25.0f   /* MPU6050 zero-rate spec is +/-20 */

/* ------------------------------------------------------------------------
 * 8. IMU health thresholds
 * ------------------------------------------------------------------------ */
#define BB_CFG_IMU_MAX_CONSEC_FAIL      2       /* failed reads in a row */
#define BB_CFG_IMU_STALE_US             12000   /* age of last good sample */
#define BB_CFG_IMU_FROZEN_SAMPLES       50      /* bit-identical samples in a row */
#define BB_CFG_IMU_RANGE_MIN_G          0.20f   /* implausible |a| ... */
#define BB_CFG_IMU_RANGE_MAX_G          3.50f
#define BB_CFG_IMU_RANGE_SAMPLES        25      /* ... for this many samples */

/* ------------------------------------------------------------------------
 * 9. Controller defaults (runtime tunable with `set`, not persisted)
 * ------------------------------------------------------------------------
 * Output u is a normalised motor command, -1..+1 of full PWM duty.
 * Units: kp [1/deg], ki [1/(deg*s)], kd [1/(deg/s)].
 *
 * UNVALIDATED starting values, from simulation only:
 *   - kp is the offline study's gain (BalanceBot_Simple_v3_Physics: 50 V/rad
 *     with a 4.5 V limit) converted to duty per degree for a 5 V motor rail:
 *     k_norm = k_sim * (pi/180) / 5.0. The study's ki and kd convert to
 *     0.2793 and 0.00524.
 *   - The study fed the controller a perfect pitch angle. With this
 *     firmware's real estimator and an accelerometer that also feels the
 *     robot's own acceleration (firmware/test/host), those ki/kd fall over
 *     in simulation. ki = 4x and kd = 3x the study values, with a 1 s filter
 *     time constant, stayed upright in that simulation from +/-4 deg, while
 *     rolling roughly 0.75 m. That is the only basis for the numbers below.
 * Both simulations use assumed masses and vendor motor data. Expect to
 * retune on the real robot (README, stage 3).
 */
#define BB_CFG_KP                       0.1745f
#define BB_CFG_KI                       1.117f
#define BB_CFG_KD                       0.0157f
/* Balance-point pitch. Simulation predicts roughly +3.2 deg (forward lean)
 * for the nominal mass model, 1.5-4.9 deg over the battery travel. It must
 * be measured on the real robot (`zero` command), so the default is 0. */
#define BB_CFG_TRIM_DEG                 0.0f
#define BB_CFG_OUTPUT_LIMIT             0.90f   /* 4.5 V of a 5 V rail, as simulated */
#define BB_CFG_INTEGRAL_LIMIT           0.50f   /* max |I-term| contribution to u */
/* Motor deadband compensation: minimum duty that just moves the wheels.
 * 0 disables it. Measure in stage 2 before enabling. */
#define BB_CFG_DEADBAND                 0.0f
#define BB_CFG_DEADBAND_ZERO_WINDOW     0.01f   /* |u| below this outputs exactly 0 */

/* ------------------------------------------------------------------------
 * 10. Safety thresholds
 * ------------------------------------------------------------------------
 * CAD first chassis/floor contact is ~49 deg forward, ~59 deg backward.
 * The simulated controller cannot recover from 10 deg, so cutting the motors
 * well before floor contact loses nothing.
 */
#define BB_CFG_TILT_LIMIT_DEG           30.0f   /* |pitch - trim| while armed */
#define BB_CFG_ARM_WINDOW_DEG           5.0f    /* |pitch - trim| allowed when arming */
#define BB_CFG_TEST_MAX_DUTY            0.60f   /* open-loop `test` command cap */
#define BB_CFG_TEST_MAX_MS              3000
#define BB_CFG_TEST_DEFAULT_MS          1000

/* ------------------------------------------------------------------------
 * 11. Serial console / telemetry
 * ------------------------------------------------------------------------ */
/* The console is the board's native USB port (USB Serial/JTAG), selected in
 * sdkconfig.defaults. See config_examples/sdkconfig.uart0_console for boards
 * with a USB-UART bridge instead. */
#define BB_CFG_TELEMETRY_DEFAULT_HZ     0       /* 0 = off until `tel <hz>` */
#define BB_CFG_TELEMETRY_MAX_HZ         50

/* ======================== build-time sanity checks ====================== */
#define BB_PIN_IS_SET(p)        ((p) != BB_PIN_UNASSIGNED)
/* Usable ESP32-C3 GPIOs: 0-10, 20, 21. */
#define BB_PIN_OUTPUT_OK(p)     (!BB_PIN_IS_SET(p) || \
                                 ((p) >= 0 && (p) <= 10) || (p) == 20 || (p) == 21)

#define BB_CFG_I2C_PINS_ASSIGNED \
    (BB_PIN_IS_SET(BB_CFG_PIN_I2C_SDA) && BB_PIN_IS_SET(BB_CFG_PIN_I2C_SCL))

#define BB_CFG_MOTOR_PINS_ASSIGNED \
    (BB_PIN_IS_SET(BB_CFG_PIN_LEFT_PWM) && BB_PIN_IS_SET(BB_CFG_PIN_LEFT_IN1) && \
     BB_PIN_IS_SET(BB_CFG_PIN_LEFT_IN2) && BB_PIN_IS_SET(BB_CFG_PIN_RIGHT_PWM) && \
     BB_PIN_IS_SET(BB_CFG_PIN_RIGHT_IN1) && BB_PIN_IS_SET(BB_CFG_PIN_RIGHT_IN2))

/* Motors are usable only when explicitly enabled AND fully assigned. */
#define BB_CFG_MOTORS_CONFIGURED \
    (BB_CFG_MOTOR_OUTPUT_ENABLE && BB_CFG_MOTOR_PINS_ASSIGNED)

#if BB_CFG_MOTOR_OUTPUT_ENABLE && !BB_CFG_MOTOR_PINS_ASSIGNED
#error "BB_CFG_MOTOR_OUTPUT_ENABLE is 1 but not every TB6612 pin is assigned."
#endif

#if !(BB_PIN_OUTPUT_OK(BB_CFG_PIN_I2C_SDA) && BB_PIN_OUTPUT_OK(BB_CFG_PIN_I2C_SCL) && \
      BB_PIN_OUTPUT_OK(BB_CFG_PIN_LEFT_PWM) && BB_PIN_OUTPUT_OK(BB_CFG_PIN_LEFT_IN1) && \
      BB_PIN_OUTPUT_OK(BB_CFG_PIN_LEFT_IN2) && BB_PIN_OUTPUT_OK(BB_CFG_PIN_RIGHT_PWM) && \
      BB_PIN_OUTPUT_OK(BB_CFG_PIN_RIGHT_IN1) && BB_PIN_OUTPUT_OK(BB_CFG_PIN_RIGHT_IN2) && \
      BB_PIN_OUTPUT_OK(BB_CFG_PIN_STBY))
#error "A configured pin is not a usable ESP32-C3 GPIO (0-10, 20, 21)."
#endif

#if BB_CFG_LOOP_HZ < 50 || BB_CFG_LOOP_HZ > 1000
#error "BB_CFG_LOOP_HZ must be 50..1000."
#endif

/* STBY needs a pull-down; the strapping pins need to be high at reset. */
#if BB_CFG_PIN_STBY == 2 || BB_CFG_PIN_STBY == 8 || BB_CFG_PIN_STBY == 9
#error "BB_CFG_PIN_STBY must not be a strapping pin (GPIO 2, 8, 9)."
#endif

#if BB_CFG_PWM_RESOLUTION_BITS < 8 || BB_CFG_PWM_RESOLUTION_BITS > 11
#error "BB_CFG_PWM_RESOLUTION_BITS must be 8..11 at 20 kHz (80 MHz clock)."
#endif

#endif /* BB_CONFIG_H */
