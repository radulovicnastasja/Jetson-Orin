/*
 * CPE 4700 Lab 07 - Self-Balancing Robot Using PID Control
 *
 * Sensor check (motors off):  sudo ./lab07 /dev/input/eventX
 * Balancing:                  sudo ./lab07 /dev/input/eventX Kp Ki Kd Kv
 */
#define _POSIX_C_SOURCE 200809L

#include <errno.h>
#include <math.h>
#include <poll.h>
#include <signal.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>

#include "balance_pid.h"
#include "encoder.h"
#include "gamepad.h"
#include "imu.h"
#include "pwm.h"

atomic_bool running = true;        /* used by encoder.c threads */

#define LOOP_NS     10000000L      /* 10 ms (100 Hz = BNO055 fusion rate) */
#define DT          0.010          /* s */
#define PWM_LIMIT   0.25           /* initial motor-direction test (driver max 0.80) */
#define THETA0      (-0.03)        /* Lab 05 balance angle, deg */
#define MAX_LEAN    2.0            /* theta_target limit around THETA0, deg */
#define MAX_TILT    4.0            /* Lab 05 cutoff: robot has fallen, deg */
#define SPEED_CMD   15.0           /* Lab 06 speed command (encoder units) */
#define STEER_PWM   0.06           /* steering correction */
#define STARTUP_TRIES   200        /* IMU startup timeout: 200 x 10 ms = 2 s */
#define STARTUP_STABLE  10         /* consecutive valid samples required */
#define STARTUP_STEP    1.0        /* max change between samples, deg */

/* Lab 05/06 hardware mapping: motor0 = left, motor1 = right */
#define LEFT_MOTOR_SIGN   (-1)     /* motor0 needs negative duty for forward */
#define RIGHT_MOTOR_SIGN  (+1)
#define LEFT_ENCODER      1        /* Lab 04/06: ENCODER(m) = 1 - m */
#define RIGHT_ENCODER     0
#define LEFT_ENC_SIGN     (+1)     /* confirmed by Lab 06 log */
#define RIGHT_ENC_SIGN    (-1)     /* VERIFY (Lab 07 procedure 10.1) */
#define STEER_SIGN        (-1)     /* D-pad Right -> left wheel faster; VERIFY */

/* Same units as encoder_get_speed(): 68220200/4 / delta_ns per edge */
#define ENC_SCALE   (68220200.0 / 4.0 / 1e9)

static volatile sig_atomic_t quit = 0;
static void on_signal(int sig) { (void)sig; quit = 1; }

static double clamp(double x, double lim)
{
    return x > lim ? lim : (x < -lim ? -lim : x);
}

/* Lab 05 pitch normalization */
static double normalized_pitch(double raw)
{
    if (!isfinite(raw))
        return NAN;
    double a = raw - 180.0;
    while (a < -180.0) a += 360.0;
    while (a >= 180.0) a -= 360.0;
    return a;
}

static void stop_motors(void)
{
    pwm_set_duty(0, 0.0f);
    pwm_set_duty(1, 0.0f);
}

static long elapsed_ms(struct timespec a, struct timespec b)
{
    return (b.tv_sec - a.tv_sec) * 1000L + (b.tv_nsec - a.tv_nsec) / 1000000L;
}

int main(int argc, char **argv)
{
    const char *device = "/dev/input/event6";
    bool motors_enabled = false;
    double kp = 0, ki = 0, kd = 0, kv = 0;

    if (argc >= 2)
        device = argv[1];
    if (argc == 6) {
        motors_enabled = true;
        kp = atof(argv[2]);
        ki = atof(argv[3]);
        kd = atof(argv[4]);
        kv = atof(argv[5]);
    } else if (argc > 2) {
        fprintf(stderr, "Usage: %s [/dev/input/eventX [Kp Ki Kd Kv]]\n",
                argv[0]);
        return 1;
    }

    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);

    /* ---- initialization ---- */
    gamepad_t pad;
    if (gamepad_open(&pad, device) != 0)
        return 1;

    if (pwm_init() != 0) {
        gamepad_close(&pad);
        return 1;
    }
    stop_motors();

    if (imu_init() != 0) {
        pwm_cleanup();
        gamepad_close(&pad);
        return 1;
    }

    /* Wait for a valid, stable pitch before the control loop starts.
     * Until fusion output is ready the BNO055 reads -180 deg here. */
    int stable = 0;
    double last = NAN;
    for (int i = 0; i < STARTUP_TRIES && !quit && stable < STARTUP_STABLE; i++) {
        double p = normalized_pitch(get_imu_pitch());
        if (isfinite(p) && fabs(p) < 179.0 &&
            (!isfinite(last) || fabs(p - last) < STARTUP_STEP))
            stable++;
        else
            stable = 0;
        last = p;
        nanosleep(&(struct timespec){ .tv_sec = 0, .tv_nsec = LOOP_NS }, NULL);
    }
    if (stable < STARTUP_STABLE) {
        stop_motors();
        fprintf(stderr, "No valid, stable IMU pitch: motors stay off\n");
        imu_cleanup();
        pwm_cleanup();
        gamepad_close(&pad);
        return 1;
    }
    printf("IMU ready: pitch=%+.2f deg\n", last);

    if (encoder_init() != 0) {
        atomic_store(&running, false);
        imu_cleanup();
        pwm_cleanup();
        gamepad_close(&pad);
        return 1;
    }

    FILE *log = fopen("lab07_log.csv", "w");
    if (!log) {
        perror("lab07_log.csv");
        atomic_store(&running, false);
        encoder_cleanup();
        imu_cleanup();
        pwm_cleanup();
        gamepad_close(&pad);
        return 1;
    }
    fprintf(log, "time_ms,target_speed,measured_speed,pitch_deg,"
                 "pitch_target_deg,error_deg,pid_output,left_pwm,right_pwm\n");

    balance_pid_t pid;
    balance_pid_init(&pid, kp, ki, kd);

    printf("Lab 07: %s  Kp=%g Ki=%g Kd=%g Kv=%g\n",
           motors_enabled ? "BALANCING" : "SENSOR CHECK (motors off)",
           kp, ki, kd, kv);
    puts("D-pad Up/Down = forward/reverse, Left/Right = steer, START = exit");

    struct timespec start, next, now;
    clock_gettime(CLOCK_MONOTONIC, &start);
    next = start;
    long next_log_ms = 20;          /* current elapsed time (0) + 20 */
    long next_print_ms = 0;
    long prev_left = encoder_get_count(LEFT_ENCODER);
    long prev_right = encoder_get_count(RIGHT_ENCODER);
    int fault = 0;

    while (!quit) {
        /* 1. Read gamepad inputs */
        struct pollfd pfd = { .fd = pad.fd, .events = POLLIN };
        int pr = poll(&pfd, 1, 0);
        if ((pr < 0 && errno != EINTR) ||
            (pr > 0 && (pfd.revents & (POLLERR | POLLHUP | POLLNVAL))) ||
            (pr > 0 && gamepad_poll(&pad) < 0)) {
            stop_motors();
            fprintf(stderr, "Gamepad disconnected: motors stopped\n");
            fault = 1;
            break;
        }
        if (!pad.running)                       /* START button */
            break;

        /* 2. Update desired speed command (0 when no Up/Down) */
        double target_speed = 0.0;
        if (!pad.stopped && pad.vertical != 0)
            target_speed = pad.vertical * SPEED_CMD;

        /* 3. Estimate vehicle speed from encoder counts */
        long cl = encoder_get_count(LEFT_ENCODER);
        long cr = encoder_get_count(RIGHT_ENCODER);
        double v_left = LEFT_ENC_SIGN * ENC_SCALE * (cl - prev_left) / DT;
        double v_right = RIGHT_ENC_SIGN * ENC_SCALE * (cr - prev_right) / DT;
        prev_left = cl;
        prev_right = cr;
        double measured_speed = 0.5 * (v_left + v_right);

        /* 4. Pitch-angle target: theta0 + Kv*(v_target - v_measured), limited */
        double pitch_target = THETA0 +
            clamp(kv * (target_speed - measured_speed), MAX_LEAN);

        /* 5. Read IMU */
        double pitch = normalized_pitch(get_imu_pitch());
        if (!isfinite(pitch)) {
            stop_motors();
            fprintf(stderr, "IMU read failed: motors stopped\n");
            fault = 1;
            break;
        }
        if (motors_enabled && fabs(pitch - THETA0) > MAX_TILT) {
            stop_motors();
            fprintf(stderr, "Tilt %.2f deg exceeds limit: motors stopped\n",
                    pitch);
            fault = 1;
            break;
        }

        /* 6. Controller error */
        double error = pitch_target - pitch;

        /* 7. PID output */
        double u = balance_pid_update(&pid, error, DT);

        /* 8. Steering correction */
        double u_steer = STEER_SIGN * pad.horizontal * STEER_PWM;

        /* 9. Left / right motor commands, clamped to PWM range */
        double left_pwm = clamp(u - u_steer, PWM_LIMIT);
        double right_pwm = clamp(u + u_steer, PWM_LIMIT);

        /* 10. Apply PWM outputs */
        if (motors_enabled) {
            pwm_set_duty(0, (float)(LEFT_MOTOR_SIGN * left_pwm));
            pwm_set_duty(1, (float)(RIGHT_MOTOR_SIGN * right_pwm));
        } else {
            left_pwm = right_pwm = 0.0;
        }

        /* 11. Record logged data every 20 ms */
        clock_gettime(CLOCK_MONOTONIC, &now);
        long time_ms = elapsed_ms(start, now);
        if (time_ms >= next_log_ms) {
            fprintf(log, "%ld,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\n",
                    time_ms, target_speed, measured_speed, pitch,
                    pitch_target, error, u, left_pwm, right_pwm);
            next_log_ms += 20;
        }
        if (time_ms >= next_print_ms) {
            printf("pitch=%+6.2f  vL=%+6.1f vR=%+6.1f v=%+6.1f  "
                   "target=%+5.1f  u=%+.3f\n",
                   pitch, v_left, v_right, measured_speed, target_speed, u);
            next_print_ms += 500;
        }

        /* 12. Wait until the next control-loop period */
        next.tv_nsec += LOOP_NS;
        if (next.tv_nsec >= 1000000000L) {
            next.tv_nsec -= 1000000000L;
            next.tv_sec++;
        }
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);
    }

    /* ---- shutdown ---- */
    stop_motors();
    fclose(log);
    atomic_store(&running, false);
    encoder_cleanup();
    imu_cleanup();
    pwm_cleanup();
    gamepad_close(&pad);
    puts("Motors stopped, lab07_log.csv closed.");
    return fault;
}
