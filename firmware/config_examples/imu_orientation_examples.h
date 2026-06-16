/*
 * imu_orientation_examples.h - EXAMPLE values for section 4 of
 * main/bb_config.h (sensor orientation). Reference only: nothing includes
 * this file. Copy the block that matches your board into bb_config.h.
 *
 * Which block is right depends on how YOUR MPU6050 breakout sits on the
 * chassis, which has not been inspected. Read the axis arrows printed on the
 * breakout (X and Y in the board plane, Z out of the component side), then
 * confirm with the stage-1 checks in the README before trusting any of them.
 *
 * Robot body frame: +X = toward the right wheel, +Y = front, +Z = up.
 * For each body axis: which chip axis points along it (0 = X, 1 = Y, 2 = Z)
 * and with which sign. The three rows must form a right-handed rotation; the
 * firmware reports a CONFIG fault at boot if they do not.
 *
 * How to derive your own: for body X, find the chip axis lying along the
 * wheel axle. If its arrow points to the right wheel the sign is +1, else
 * -1. Repeat for front (body Y) and up (body Z).
 */

/* ---- A. Board flat and level, component side up, chip X toward the right
 *         wheel, chip Y toward the front. (Identity: the shipped default.) */
#if 0
#define BB_CFG_IMU_BODY_X_AXIS  0
#define BB_CFG_IMU_BODY_X_SIGN  (+1)
#define BB_CFG_IMU_BODY_Y_AXIS  1
#define BB_CFG_IMU_BODY_Y_SIGN  (+1)
#define BB_CFG_IMU_BODY_Z_AXIS  2
#define BB_CFG_IMU_BODY_Z_SIGN  (+1)
#endif

/* ---- B. Board upright against the back web (the v3 chassis plinth),
 *         component side facing the FRONT (chip Z = +Y), chip X toward the
 *         right wheel, so chip Y points DOWN. */
#if 0
#define BB_CFG_IMU_BODY_X_AXIS  0
#define BB_CFG_IMU_BODY_X_SIGN  (+1)
#define BB_CFG_IMU_BODY_Y_AXIS  2
#define BB_CFG_IMU_BODY_Y_SIGN  (+1)
#define BB_CFG_IMU_BODY_Z_AXIS  1
#define BB_CFG_IMU_BODY_Z_SIGN  (-1)
#endif

/* ---- C. As B, but rotated 180 deg in its own plane: component side facing
 *         the front, chip X toward the LEFT wheel, chip Y pointing UP. */
#if 0
#define BB_CFG_IMU_BODY_X_AXIS  0
#define BB_CFG_IMU_BODY_X_SIGN  (-1)
#define BB_CFG_IMU_BODY_Y_AXIS  2
#define BB_CFG_IMU_BODY_Y_SIGN  (+1)
#define BB_CFG_IMU_BODY_Z_AXIS  1
#define BB_CFG_IMU_BODY_Z_SIGN  (+1)
#endif

/* ---- D. Board upright, component side facing the front, rotated 90 deg:
 *         chip X pointing UP, chip Y toward the right wheel. */
#if 0
#define BB_CFG_IMU_BODY_X_AXIS  1
#define BB_CFG_IMU_BODY_X_SIGN  (+1)
#define BB_CFG_IMU_BODY_Y_AXIS  2
#define BB_CFG_IMU_BODY_Y_SIGN  (+1)
#define BB_CFG_IMU_BODY_Z_AXIS  0
#define BB_CFG_IMU_BODY_Z_SIGN  (+1)
#endif

/* ---- E. Board upright, component side facing the front, rotated the other
 *         way: chip X pointing DOWN, chip Y toward the left wheel. */
#if 0
#define BB_CFG_IMU_BODY_X_AXIS  1
#define BB_CFG_IMU_BODY_X_SIGN  (-1)
#define BB_CFG_IMU_BODY_Y_AXIS  2
#define BB_CFG_IMU_BODY_Y_SIGN  (+1)
#define BB_CFG_IMU_BODY_Z_AXIS  0
#define BB_CFG_IMU_BODY_Z_SIGN  (-1)
#endif
