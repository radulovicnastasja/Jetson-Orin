#ifndef PID_H
#define PID_H

typedef struct
{
    double kp;
    double ki;
    double kd;

    double integral;
    double previous_error;
    double filtered_derivative;

    double output_limit;
    double integral_limit;

    int initialized;

} PID;

void pid_reset(PID *pid);

double pid_update(PID *pid,
                  double target,
                  double measured,
                  double dt);

#endif
