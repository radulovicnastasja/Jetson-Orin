#include "pid.h"
#include <math.h>

#define FILTER_TAU 0.020

static double clamp(double value, double limit)
{
    if (value > limit)
        return limit;

    if (value < -limit)
        return -limit;

    return value;
}

void pid_reset(PID *pid)
{
    pid->integral = 0.0;
    pid->previous_error = 0.0;
    pid->filtered_derivative = 0.0;
    pid->initialized = 0;
}

double pid_update(PID *pid,
                  double target,
                  double measured,
                  double dt)
{
    if (!isfinite(target) ||
        !isfinite(measured) ||
        !isfinite(dt) ||
        dt <= 0.0)
    {
        return NAN;
    }

    double error = target - measured;

    // Proportional
    double P = pid->kp * error;

    // Integral
    if (pid->ki != 0.0)
    {
        pid->integral += error * dt;

        pid->integral = clamp(
            pid->integral,
            pid->integral_limit);
    }

    double I = pid->ki * pid->integral;

    // Filtered derivative
    double derivative = 0.0;

    if (pid->initialized)
    {
        derivative =
            (error - pid->previous_error) / dt;
    }

    double alpha = dt / (FILTER_TAU + dt);

    pid->filtered_derivative +=
        alpha * (derivative -
                 pid->filtered_derivative);

    double D =
        pid->kd * pid->filtered_derivative;

    pid->previous_error = error;
    pid->initialized = 1;

    double output = P + I + D;

    if (!isfinite(output))
        return NAN;

    return clamp(output, pid->output_limit);
}
