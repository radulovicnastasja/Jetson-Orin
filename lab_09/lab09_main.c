#define _POSIX_C_SOURCE 200809L

#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <stdatomic.h>
#include <signal.h>
#include <time.h>
#include <math.h>
#include <poll.h>
#include <errno.h>
#include <string.h>
#include <linux/input.h>
#include <sys/ioctl.h>

#include "encoder.h"
#include "imu.h"
#include "pwm.h"
#include "pid.h"
#include "vision_receiver.h"

#define DT 0.01
#define DT_NS 10000000L

#define KP 0.1000
#define KI 0.1000
#define KD 0.0044
#define KV 0.0000

#define TARGET_PITCH_DEG (-4.50)
#define MIN_PITCH_DEG (-12.0)
#define MAX_PITCH_DEG 9.5

#define MAX_DUTY 0.25
#define MAX_LEAN 0.25

#define FEEDBACK_ENCODER 1

#define MOTOR0_SIGN (-1)
#define MOTOR1_SIGN (+1)

#define TEST_DURATION 30.0

atomic_bool running = ATOMIC_VAR_INIT(true);

static volatile sig_atomic_t quit = 0;

static void on_signal(int sig)
{
    (void)sig;
    quit = 1;
}

static double clamp(double x, double limit)
{
    if (x > limit)
        return limit;

    if (x < -limit)
        return -limit;

    return x;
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

static double elapsed(struct timespec start,
                      struct timespec now)
{
    return (now.tv_sec - start.tv_sec)
         + (now.tv_nsec - start.tv_nsec) / 1e9;
}

static void add_period(struct timespec *next)
{
    next->tv_nsec += DT_NS;

    if (next->tv_nsec >= 1000000000L)
    {
        next->tv_nsec -= 1000000000L;
        next->tv_sec++;
    }
}


static int stop_motors(void)
{
    int a = pwm_set_duty(0, 0.0f);
    int b = pwm_set_duty(1, 0.0f);

    return a || b;
}

int main(void)
{
    setvbuf(stdout, NULL, _IONBF, 0);

    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);


    if (vision_receiver_start() != 0)
        return 1;

    VisionTarget cmd = {0};
    unsigned int seen = 0;

    PID controller = {
        .kp = KP,
        .ki = KI,
        .kd = KD,
        .output_limit = MAX_DUTY,
        .integral_limit = 10.0
    };

    pid_reset(&controller);

    if (imu_init() != 0)
    {
        vision_receiver_end();
        return 1;
    }

    if (encoder_init() != 0)
    {
        fprintf(stderr, "Encoder initialization failed\n");
        atomic_store(&running, false);
        imu_cleanup();
        vision_receiver_end();
        return 1;
    }

    char filename[128];

    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);

    snprintf(filename, sizeof(filename),
             "lab09_%ld_%09ld.csv",
             (long)ts.tv_sec, ts.tv_nsec);

    FILE *log = fopen(filename, "wx");

    if (!log)
    {
        perror("CSV file");

        atomic_store(&running, false);
        encoder_cleanup();
        imu_cleanup();
        vision_receiver_end();

        return 1;
    }

    fprintf(log,
        "time_ms,target_speed,measured_speed,"
        "pitch_deg,pitch_target_deg,error_deg,"
        "pid_output,left_pwm,right_pwm,"
        "encoder_count,steering,"
        "detected_color,red_percent,green_percent,"
        "target_turn,sequence\n");

    puts("LAB 09 - VISION CONTROLLED ROBOT");

    printf("Kp=%.4f Ki=%.4f Kd=%.4f Kv=%.4f\n",
           KP, KI, KD, KV);

    printf("Target pitch: %.2f degrees\n",
           TARGET_PITCH_DEG);

    printf("Feedback encoder: %d\n",
           FEEDBACK_ENCODER);

    puts("Vision commands enabled after ARM.");
    puts("Show red to return to zero motion targets.");
    puts("Ctrl+C exits the program.");

    int pwm_ready = 0;
    int failed = 0;

    struct timespec warmup = {1, 0};
    nanosleep(&warmup, NULL);


    printf("\nLIVE PITCH MONITOR\n");
    printf("Target: %.2f degrees\n", TARGET_PITCH_DEG);
    printf("Hold RED, type ARM and press ENTER when READY\n\n");

    while (!quit)
    {
        double current =
            normalized_pitch(get_imu_pitch());

        if (!isfinite(current))
        {
            fprintf(stderr, "IMU failure\n");
            failed = 1;
            goto cleanup;
        }

        double difference =
            fabs(current - TARGET_PITCH_DEG);

        printf("\rPitch: %+7.2f | Target: %+7.2f | "
               "Error: %5.2f | %-12s",
               current,
               TARGET_PITCH_DEG,
               difference,
               difference <= 1.5 ?
               "READY" : "ADJUST");

        fflush(stdout);

        struct pollfd terminal = {
            .fd = 0,
            .events = POLLIN
        };

        int status = poll(&terminal, 1, 100);

        if (status > 0 &&
            (terminal.revents & POLLIN))
            break;

        if (status < 0 ||
            (terminal.revents &
            (POLLERR | POLLHUP | POLLNVAL)))
        {
            failed = 1;
            goto cleanup;
        }
    }

    if (quit)
        goto cleanup;

    printf("\n");

    char input[32];

    if (!fgets(input, sizeof(input), stdin) ||
        strcmp(input, "ARM\n") != 0 || quit)
    {
        puts("Arming cancelled.");
        goto cleanup;
    }

    vision_receiver_enable();
    for (int k = 0; k < 20 && !quit; k++) {
        struct timespec wait = {0, 10000000L};
        nanosleep(&wait, NULL);
        if (vision_receiver_read(&cmd) != 0) { failed = 1; goto cleanup; }
    }
    if (vision_receiver_read(&cmd) != 0 ||
        quit || cmd.seq != 0 || strcmp(cmd.color, "RED") != 0)
    {
        puts("Arming rejected - hold RED with camera running.");
        failed = 1;
        goto cleanup;
    }

    double initial_pitch =
        normalized_pitch(get_imu_pitch());

    if (!isfinite(initial_pitch) ||
        fabs(initial_pitch - TARGET_PITCH_DEG) > 1.5)
    {
        printf("Arming rejected. Pitch: %.2f\n",
               initial_pitch);
        failed = 1;
        goto cleanup;
    }

    if (pwm_init() != 0)
    {
        fprintf(stderr, "PWM initialization failed\n");
        failed = 1;
        goto cleanup;
    }

    pwm_ready = 1;

    if (stop_motors() != 0)
    {
        failed = 1;
        goto cleanup;
    }

    vision_receiver_enable();

    pid_reset(&controller);

    puts("ARMED - ACTIVE TEST");
    puts("Show red to balance in place. Ctrl+C exits.");

    struct timespec start, now, next;
    struct timespec speed_time;

    clock_gettime(CLOCK_MONOTONIC, &start);

    next = start;
    speed_time = start;

    long previous_count =
        encoder_get_count(FEEDBACK_ENCODER);

    double measured_speed = 0.0;
    double filtered_speed = 0.0;
    double saturation_time = 0.0;

    int counter = 0;

    while (!quit &&
           atomic_load(&running))
    {
        clock_gettime(CLOCK_MONOTONIC, &now);

        double t = elapsed(start, now);

        if (t >= TEST_DURATION)
            break;

        // 1. Read vision commands

        if (vision_receiver_read(&cmd) != 0)
        {
            fprintf(stderr, "Vision receiver fault.\n");
            failed = 1;
            break;
        }

        if (cmd.seq != seen)
        {
            seen = cmd.seq;

            printf("Command: %s | Speed: %.2f | Turn: %.3f\n",
                   cmd.color,
                   cmd.speed,
                   cmd.turn);
        }

        // 2. Desired vehicle speed

        double target_speed = cmd.speed;

        // 3. Encoder speed in counts per second

        long count =
            encoder_get_count(FEEDBACK_ENCODER);

        double speed_dt = elapsed(speed_time, now);

        if (speed_dt >= 0.05)
        {
            measured_speed =
                (count - previous_count) / speed_dt;

            previous_count = count;
            speed_time = now;
        }

        // 4. Filtered velocity feedback

        const double velocity_tau = 0.05;

        double velocity_alpha =
            DT / (velocity_tau + DT);

        filtered_speed += velocity_alpha *
            (measured_speed - filtered_speed);

        // Vision speed command converted to lean

        const double command_gain = 0.002;

        double requested_lean =
            -command_gain * target_speed;

        // Smooth vision transitions

        static double command_lean = 0.0;

        command_lean += 0.10 *
            (requested_lean - command_lean);

        // Encoder velocity feedback

        double velocity_correction =
            KV * filtered_speed;

        // Combined pitch target

        double pitch_offset =
            clamp(command_lean + velocity_correction,
                  MAX_LEAN);

        double target_pitch =
            TARGET_PITCH_DEG + pitch_offset;

        // 5. Read IMU

        double pitch =
            normalized_pitch(get_imu_pitch());

        if (!isfinite(pitch) ||
            !isfinite(measured_speed))
        {
            fprintf(stderr, "Invalid sensor data\n");
            failed = 1;
            break;
        }

        // 6. Calculate pitch error

        double error = target_pitch - pitch;

        double output = 0.0;
        double steering = 0.0;
        double left_pwm = 0.0;
        double right_pwm = 0.0;

        if (pitch <= MIN_PITCH_DEG ||
            pitch >= MAX_PITCH_DEG)
        {
            stop_motors();
            fprintf(stderr,
                    "Pitch cutoff: %.2f\n", pitch);
            failed = 1;
            break;
        }

        int enabled = 1;

        if (enabled)
        {
            // 7. PID controller

            output = pid_update(&controller,
                                target_pitch,
                                pitch,
                                DT);

            if (!isfinite(output))
            {
                fprintf(stderr, "PID failure\n");
                failed = 1;
                break;
            }

            // 8. Steering correction

            steering = -cmd.turn;

            // 9. Differential motor commands

            double left =
                clamp(output - steering, MAX_DUTY);

            double right =
                clamp(output + steering, MAX_DUTY);

            left_pwm = MOTOR0_SIGN * left;
            right_pwm = MOTOR1_SIGN * right;
        }
        else
        {
            pid_reset(&controller);
        }

        // Additional saturation protection

        if (fabs(output) >= MAX_DUTY - 0.001 ||
            fabs(left_pwm) >= MAX_DUTY - 0.001 ||
            fabs(right_pwm) >= MAX_DUTY - 0.001)
            saturation_time += DT;
        else
            saturation_time = 0.0;

        if (saturation_time >= 0.15)
        {
            stop_motors();
            fprintf(stderr,
                    "Sustained PWM saturation - stopping\n");
            failed = 1;
            break;
        }

        // 10. Apply physical motor commands

        struct timespec before_pwm;
        clock_gettime(CLOCK_MONOTONIC, &before_pwm);

        if (quit ||
            elapsed(start, before_pwm) >= TEST_DURATION ||
            elapsed(now, before_pwm) > 0.05)
        {
            stop_motors();
            break;
        }

        if (pwm_set_duty(0, (float)left_pwm) != 0 ||
            quit ||
            pwm_set_duty(1, (float)right_pwm) != 0)
        {
            stop_motors();
            failed = 1;
            break;
        }

        // 11. CSV logging at 50 Hz

        static double next_log_ms = 20.0;
        double time_ms = t * 1000.0;

        if (time_ms >= next_log_ms)
        {
            if (fprintf(log,
                "%.3f,%.3f,%.3f,%.4f,%.4f,"
                "%.4f,%.5f,%.5f,%.5f,"
                "%ld,%.4f,%s,%.2f,%.2f,%.4f,%u\n",
                time_ms,
                target_speed,
                measured_speed,
                pitch,
                target_pitch,
                error,
                output,
                left_pwm,
                right_pwm,
                count,
                steering,
                cmd.color,
                cmd.red_percent, cmd.green_percent,
                cmd.turn,
                cmd.seq) < 0)
            {
                stop_motors();
                perror("CSV write");
                failed = 1;
                break;
            }

            do
            {
                next_log_ms += 20.0;
            }
            while (next_log_ms <= time_ms);
        }

        if (counter % 10 == 0)
        {
            printf("T:%5.2f | Vt:%6.1f | "
                   "Vm:%6.1f | P:%6.2f | "
                   "Pt:%6.2f | U:%+.3f | "
                   "L:%+.3f R:%+.3f | EN:%d\n",
                   t,
                   target_speed,
                   measured_speed,
                   pitch,
                   target_pitch,
                   output,
                   left_pwm,
                   right_pwm,
                   enabled);
        }

        counter++;

        // 12. Maintain 100 Hz control loop

        add_period(&next);

        int sleep_result;

        do
        {
            sleep_result = clock_nanosleep(
                CLOCK_MONOTONIC,
                TIMER_ABSTIME,
                &next,
                NULL);
        }
        while (sleep_result == EINTR && !quit);

        if (sleep_result != 0 &&
            sleep_result != EINTR)
        {
            fprintf(stderr, "Timing failure\n");
            failed = 1;
            break;
        }
    }

cleanup:

    if (pwm_ready)
    {
        if (stop_motors() != 0)
        {
            fprintf(stderr, "Motor stop failed\n");
            failed = 1;
        }

        pwm_cleanup();
    }

    atomic_store(&running, false);

    encoder_cleanup();
    imu_cleanup();
    vision_receiver_end();

    if (fclose(log) != 0)
    {
        perror("CSV close");
        failed = 1;
    }

    puts("Integrated test complete.");
    printf("Saved %s\\n", filename);

    return failed;
}
