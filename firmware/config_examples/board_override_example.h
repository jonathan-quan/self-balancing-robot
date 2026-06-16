/*
 * board_override_example.h - EXAMPLE of overriding the wiring section of
 * main/bb_config.h for a trial build, without editing that file:
 *
 *   idf.py -DBB_CONFIG_OVERRIDE=config_examples/board_override_example.h build
 *   idf.py -UBB_CONFIG_OVERRIDE reconfigure      (to go back)
 *
 * This particular map is NOT the project's wiring and has not been tested.
 * It only illustrates a robot that was wired differently: TB6612 channel A
 * on the RIGHT wheel, and STBY on the spare GPIO 10.
 *
 * Only sections 1 and 2 of bb_config.h (enable gate and pins) can be
 * overridden this way. Any pin you leave out keeps its bb_config.h value.
 * Once a map is confirmed on the robot, write it into bb_config.h itself.
 */
#ifndef BB_BOARD_OVERRIDE_EXAMPLE_H
#define BB_BOARD_OVERRIDE_EXAMPLE_H

/* Motor outputs stay off unless this is 1 (commissioning stage 2 onward). */
#define BB_CFG_MOTOR_OUTPUT_ENABLE  0

/* TB6612 channel B -> left wheel */
#define BB_CFG_PIN_LEFT_PWM         4       /* PWMB */
#define BB_CFG_PIN_LEFT_IN1         5       /* BIN1 */
#define BB_CFG_PIN_LEFT_IN2         6       /* BIN2 */

/* TB6612 channel A -> right wheel */
#define BB_CFG_PIN_RIGHT_PWM        0       /* PWMA */
#define BB_CFG_PIN_RIGHT_IN1        1       /* AIN1 */
#define BB_CFG_PIN_RIGHT_IN2        3       /* AIN2 */

#define BB_CFG_PIN_STBY             10      /* STBY, with external pull-down */

#endif /* BB_BOARD_OVERRIDE_EXAMPLE_H */
