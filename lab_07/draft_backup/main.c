#define _POSIX_C_SOURCE 200809L

#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <stdatomic.h>
#include <signal.h>
#include <math.h>
#include <time.h>
#include <errno.h>
#include <poll.h>

#include "imu.h"
#include "encoder.h"
#include "pwm.h"
#include "gamepad.h"
#include "balance_pid.h"

atomic_bool running = ATOMIC_VAR_INIT(true);

#define DT 0.001
#define PWM_LIMIT 0.60
#define BALANCE_ANGLE (-0.03)
#define MAX_TILT 4.0
#define MAX_TARGET_OFFSET 2.0
#define SPEED_TO_ANGLE 0.02
#define SLOW_SPEED 15.0
#define FAST_SPEED 40.0
#define STEER_PWM 0.06

#define MOTOR0_SIGN (-1)
#define MOTOR1_SIGN (+1)
#define ENCODER_SIGN (+1)

static volatile sig_atomic_t quit = 0;

static void handle_signal(int sig)
{
    (void)sig;
    quit = 1;
}

static double clamp(double x, double limit)
{
    return fmax(-limit, fmin(limit, x));
}

static double normalized_pitch(double raw)
{
    if (!isfinite(raw))
        return NAN;

    double angle = raw - 180.0;

    while (angle < -180.0)
        angle += 360.0;

    while (angle >= 180.0)
        angle -= 360.0;

    return angle;
}

static void stop_motors(void)
{
    pwm_set_duty(0, 0.0f);
    pwm_set_duty(1, 0.0f);
}

static void add_ns(struct timespec *t, long ns)
{
    t->tv_nsec += ns;
    if (t->tv_nsec >= 1000000000L) {
        t->tv_nsec -= 1000000000L;
        t->tv_sec++;
    }
}

static long long elapsed_ms(struct timespec a,
                            struct timespec b)
{
    return (b.tv_sec - a.tv_sec) * 1000LL
         + (b.tv_nsec - a.tv_nsec) / 1000000LL;
}

int main(int argc, char **argv)
{
    const char *device = "/dev/input/event6";
    bool motors_enabled = false;
    double kp = 0, ki = 0, kd = 0;

    if (argc == 2) {
        device = argv[1];
    } else if (argc == 6 &&
               argv[2][0] == '-' &&
               argv[2][1] == 'm') {
        device = argv[1];
        motors_enabled = true;
        kp = atof(argv[3]);
        ki = atof(argv[4]);
        kd = atof(argv[5]);

        if (!isfinite(kp) || !isfinite(ki) ||
            !isfinite(kd) || kp < 0 || ki < 0 ||
            kd < 0 || kp + ki + kd == 0) {
            fprintf(stderr, "Invalid PID gains\n");
            return 1;
        }
    } else if (argc != 1) {
        fprintf(stderr,
            "Monitor: %s /dev/input/eventX\n"
            "Motors:  %s /dev/input/eventX --motors Kp Ki Kd\n",
            argv[0], argv[0]);
        return 1;
    }

    signal(SIGINT, handle_signal);
    signal(SIGTERM, handle_signal);

    gamepad_t pad;
    if (gamepad_open(&pad, device) != 0)
        return 1;

    if (pwm_init() != 0) {
        gamepad_close(&pad);
        return 1;
    }
    stop_motors();

    if (imu_init() != 0) {
        stop_motors();
        pwm_cleanup();
        gamepad_close(&pad);
        return 1;
    }

    if (encoder_init() != 0) {
        stop_motors();
        atomic_store(&running, false);
        encoder_cleanup();
        imu_cleanup();
        pwm_cleanup();
        gamepad_close(&pad);
        return 1;
    }

    balance_pid_t pid;
    balance_pid_init(&pid, kp, ki, kd);

    FILE *log = fopen("lab07_log.csv", "w");
    if (!log) {
        perror("lab07_log.csv");
        stop_motors();
        atomic_store(&running, false);
        encoder_cleanup();
        imu_cleanup();
        pwm_cleanup();
        gamepad_close(&pad);
        return 1;
    }

    fprintf(log,
        "time_ms,target_speed,measured_speed,"
        "pitch_deg,pitch_target_deg,error_deg,"
        "pid_output,left_pwm,right_pwm\n");

    struct timespec start, next, now;
    clock_gettime(CLOCK_MONOTONIC, &start);
    next = start;

    long long next_log = 20;
    bool fault = false;

    printf("Lab 07: %s\n",
           motors_enabled ? "MOTOR TEST" : "MONITOR ONLY");
    printf("Kp=%.5f Ki=%.5f Kd=%.5f\n", kp, ki, kd);
    puts("START exits; B stops and latches motor shutdown.");

    while (!quit && pad.running) {
        struct pollfd pfd = {
            .fd = pad.fd,
            .events = POLLIN
        };

        int pr = poll(&pfd, 1, 0);

        if (pr < 0 && errno != EINTR) {
            perror("gamepad poll");
            fault = true;
            break;
        }

        if (pr > 0 &&
            (pfd.revents & (POLLERR | POLLHUP | POLLNVAL))) {
            fprintf(stderr, "Gamepad disconnected\n");
            fault = true;
            break;
        }

        if (pr > 0 && (pfd.revents & POLLIN)) {
            if (gamepad_poll(&pad) < 0) {
                fault = true;
                break;
            }
        }

        if (!pad.running)
            break;

        if (pad.brake_held || pad.stopped) {
            /* B permanently disables motors for this run. */
            if (pad.brake_held)
                motors_enabled = false;
        }

        double measured =
            ENCODER_SIGN * encoder_get_speed(1);

        double pitch =
            normalized_pitch(get_imu_pitch());

        if (!isfinite(measured) || !isfinite(pitch)) {
            fprintf(stderr, "Sensor read failure\n");
            fault = true;
            break;
        }

        if (fabs(pitch - BALANCE_ANGLE) >= MAX_TILT) {
            fprintf(stderr,
                "Tilt cutoff: pitch=%+.3f deg\n", pitch);
            fault = true;
            break;
        }

        double target_speed = 0.0;

        if (!pad.stopped && pad.vertical != 0) {
            target_speed = pad.vertical *
                (pad.fast ? FAST_SPEED : SLOW_SPEED);
        }

        double speed_error = target_speed - measured;

        double target_pitch = BALANCE_ANGLE +
            clamp(SPEED_TO_ANGLE * speed_error,
                  MAX_TARGET_OFFSET);

        double pitch_error = target_pitch - pitch;

        double pid_output =
            balance_pid_update(&pid, pitch_error, DT);

        if (!isfinite(pid_output)) {
            fprintf(stderr, "Invalid PID output\n");
            fault = true;
            break;
        }

        double steer = pad.horizontal * STEER_PWM;

        double left = clamp(
            MOTOR0_SIGN * (pid_output - steer),
            PWM_LIMIT);

        double right = clamp(
            MOTOR1_SIGN * (pid_output + steer),
            PWM_LIMIT);

        if (!motors_enabled) {
            left = 0;
            right = 0;
        }

        if (pwm_set_duty(0, (float)left) != 0 ||
            pwm_set_duty(1, (float)right) != 0) {
            fprintf(stderr, "PWM write failure\n");
            fault = true;
            break;
        }

        clock_gettime(CLOCK_MONOTONIC, &now);
        long long ms = elapsed_ms(start, now);

        if (ms >= next_log) {
            fprintf(log,
                "%lld,%.3f,%.3f,%.3f,%.3f,"
                "%.3f,%.3f,%.3f,%.3f\n",
                ms, target_speed, measured,
                pitch, target_pitch, pitch_error,
                pid_output, left, right);

            next_log = ((ms / 20) + 1) * 20;
        }

        add_ns(&next, 1000000L);
        clock_nanosleep(
            CLOCK_MONOTONIC, TIMER_ABSTIME,
            &next, NULL);

        clock_gettime(CLOCK_MONOTONIC, &now);
        if (elapsed_ms(next, now) > 10)
            next = now;
    }

    stop_motors();
    fclose(log);

    atomic_store(&running, false);
    encoder_cleanup();
    imu_cleanup();
    pwm_cleanup();
    gamepad_close(&pad);

    puts("Motors stopped. Lab 07 CSV saved.");

    return fault ? 1 : 0;
}
