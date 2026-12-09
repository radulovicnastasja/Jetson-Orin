#include "balance_pid.h"

void balance_pid_init(balance_pid_t *pid, double kp, double ki, double kd)
{
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->integral = 0.0;
    pid->previous_error = 0.0;
    pid->first = 1;
}

double balance_pid_update(balance_pid_t *pid, double error, double dt)
{
    /* Proportional term */
    double p = pid->kp * error;

    /* Integral term: integral of e(t) dt */
    pid->integral += error * dt;
    double i = pid->ki * pid->integral;

    /* Derivative term: de/dt (zero on the first sample) */
    double derivative = pid->first ? 0.0
                      : (error - pid->previous_error) / dt;
    double d = pid->kd * derivative;

    pid->previous_error = error;
    pid->first = 0;

    return p + i + d;
}
