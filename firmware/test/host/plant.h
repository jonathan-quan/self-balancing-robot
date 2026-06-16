/*
 * plant.h - planar wheeled-inverted-pendulum model for host tests.
 *
 * A C port of the equations and nominal parameters in the project's offline
 * physics study (BalanceBot_Simple_v3_Physics/study.py, results.json).
 * It exists to check the firmware's sign conventions and control law in
 * closed loop. It is a SIMULATION built on assumed masses and vendor motor
 * data; passing these tests is not evidence that the real robot balances.
 */
#ifndef PLANT_H
#define PLANT_H

typedef struct {
    double x;       /* wheel travel [m], + = toward the robot's front (+Y) */
    double v;       /* [m/s] */
    double theta;   /* centre-of-mass lean from vertical [rad], + = forward */
    double w;       /* [rad/s] */
    double tau;     /* total wheel torque, both motors [N m] */
} plant_state_t;

typedef struct {
    double lag_s;           /* first-order motor torque response */
    double supply_v;        /* motor rail voltage that duty 1.0 represents */
    double torque_fraction; /* fraction of voltage-scaled stall torque available */
    double dead_v;          /* motor deadband [V] */
} plant_params_t;

/* Chassis pitch at which the centre of mass is over the axle [deg]. */
double plant_balance_pitch_deg(void);
/* Chassis pitch (what the IMU measures) for a given state [deg]. */
double plant_chassis_pitch_deg(const plant_state_t *s);

void plant_default_params(plant_params_t *p);
/* Advances the plant by dt_s with a constant signed motor duty (-1..+1).
 * Writes linear and angular acceleration at the start of the step. */
void plant_step(plant_state_t *s, const plant_params_t *p, double duty, double dt_s,
                double *x_acc, double *w_acc);

#endif /* PLANT_H */
