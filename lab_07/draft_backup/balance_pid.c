#include "balance_pid.h"
#include <math.h>

static double clamp(double x, double limit)
{
    return fmax(-limit, fmin(limit, x));
}

void balance_pid_reset(balance_pid_t *pid)
{
    pid->integral = 0.0;
    pid->previous_error = 0.0;
    pid->first = 1;
}

void balance_pid_init(balance_pid_t *pid,
                      double kp, double ki, double kd)
{
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    balance_pid_reset(pid);
}

double balance_pid_update(balance_pid_t *pid,
                          double error, double dt)
{
    if (!isfinite(error) || !isfinite(dt) || dt <= 0)
        return NAN;

    double derivative = pid->first ? 0.0 :
        (error - pid->previous_error) / dt;

    pid->integral = clamp(
        pid->integral + error * dt, 100.0);

    pid->previous_error = error;
    pid->first = 0;

    return pid->kp * error
         + pid->ki * pid->integral
         + pid->kd * derivative;
}
