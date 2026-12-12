#define _POSIX_C_SOURCE 200809L

#include <stdio.h>
#include <signal.h>
#include <time.h>
#include <string.h>
#include <poll.h>

#include "gamepad.h"
#include "pwm.h"

#define DEVICE "/dev/input/event6"
#define TEST_DURATION 20.0
#define SLOW_SPEED 0.08
#define FAST_SPEED 0.12
#define STEERING 0.07
#define MAX_DUTY 0.15

static volatile sig_atomic_t quit = 0;

static void on_signal(int sig)
{
    (void)sig;
    quit = 1;
}

static double clamp(double x)
{
    if (x > MAX_DUTY) return MAX_DUTY;
    if (x < -MAX_DUTY) return -MAX_DUTY;
    return x;
}

static double seconds(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec + t.tv_nsec / 1e9;
}

int main(void)
{
    setbuf(stdout, NULL);

    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);

    gamepad_t pad;

    if (gamepad_open(&pad, DEVICE))
        return 1;

    printf("\nLAB 07 - GAMEPAD MOTOR TEST\n");
    printf("Duration: 20 seconds\n");
    printf("WHEELS MUST BE ELEVATED\n");
    printf("UP/DOWN: Forward/Reverse\n");
    printf("LEFT/RIGHT: Steering\n");
    printf("X: Toggle speed\n");
    printf("B: Stop\n");
    printf("START: Exit\n");

    char input[32];

    printf("Type ARM to begin: ");

    if (!fgets(input, sizeof(input), stdin) ||
        strcmp(input, "ARM\n") != 0 || quit)
    {
        gamepad_close(&pad);
        return 0;
    }

    if (pwm_init() != 0)
    {
        gamepad_close(&pad);
        return 1;
    }

    double start = seconds();
    double next_print = 0.0;
    double previous = start;

    int failed = 0;

    puts("ACTIVE - Tap UP and release once to rearm.");

    while (!quit && pad.running)
    {
        double now = seconds();
        double t = now - start;

        if (t >= TEST_DURATION)
            break;

        if (now - previous > 0.05)
        {
            puts("Timing fault");
            failed = 1;
            break;
        }

        previous = now;

        struct pollfd pfd = {
            .fd = pad.fd,
            .events = POLLIN
        };

        if (poll(&pfd, 1, 0) < 0 ||
            (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) ||
            gamepad_poll(&pad) < 0)
        {
            puts("Gamepad error");
            failed = 1;
            break;
        }

        if (!pad.running || pad.brake_held || quit)
        {
            puts("Stop requested");
            break;
        }

        double left = 0.0;
        double right = 0.0;

        if (pad.armed && !pad.stopped)
        {
            double speed =
                pad.vertical *
                (pad.fast ? FAST_SPEED : SLOW_SPEED);

            double steer =
                pad.horizontal *
                (pad.vertical ? 0.03 : STEERING);

            left = -clamp(speed + steer);
            right = clamp(speed - steer);
        }

        if (seconds() - start >= TEST_DURATION || quit)
            break;

        if (pwm_set_duty(0, left) != 0 ||
            quit ||
            pwm_set_duty(1, right) != 0)
        {
            puts("PWM error");
            failed = 1;
            break;
        }

        if (t >= next_print)
        {
            printf("T:%5.2f | V:%2d H:%2d | "
                   "L:%+.3f R:%+.3f | %s\n",
                   t, pad.vertical, pad.horizontal,
                   left, right,
                   pad.fast ? "FAST" : "SLOW");

            next_print = t + 0.10;
        }

        struct timespec delay = {0, 10000000L};
        nanosleep(&delay, NULL);
    }

    pwm_set_duty(0, 0.0);
    pwm_set_duty(1, 0.0);

    pwm_cleanup();
    gamepad_close(&pad);

    puts("Controller test complete.");

    return failed;
}
