#ifndef BALANCE_PID_H
#define BALANCE_PID_H

/* Lab 07 Section 6:  u = Kp*e + Ki*integral(e dt) + Kd*de/dt */
typedef struct {
    double kp, ki, kd;
    double integral;
    double previous_error;
    int first;
} balance_pid_t;

void balance_pid_init(balance_pid_t *pid, double kp, double ki, double kd);
double balance_pid_update(balance_pid_t *pid, double error, double dt);

#endif
