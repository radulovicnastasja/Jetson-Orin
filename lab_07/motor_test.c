#define _POSIX_C_SOURCE 200809L

#include <stdio.h>
#include <stdlib.h>
#include <signal.h>
#include <time.h>
#include <string.h>
#include "pwm.h"

static volatile sig_atomic_t quit = 0;

static void on_signal(int sig)
{
    (void)sig;
    quit = 1;
}

static int stop_motors(void)
{
    int a = pwm_set_duty(0, 0.0f);
    int b = pwm_set_duty(1, 0.0f);

    return a || b;
}

int main(int argc, char **argv)
{
    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);

    if (argc != 2 ||
        (strcmp(argv[1], "forward") != 0 &&
         strcmp(argv[1], "reverse") != 0))
    {
        printf("Usage: ./motor_test forward|reverse\n");
        return 1;
    }

    float duty = 0.10f;

    if (strcmp(argv[1], "reverse") == 0)
        duty = -duty;

    printf("Motor direction test: %s\n", argv[1]);
    printf("Duty cycle: 10 percent\n");
    printf("Duration: 0.5 seconds\n");
    printf("Wheels must be elevated.\n");
    printf("Type ARM to begin: ");
    fflush(stdout);

    char input[32];

    if (!fgets(input, sizeof(input), stdin) ||
        strcmp(input, "ARM\n") != 0 || quit)
    {
        puts("Test cancelled.");
        return 0;
    }

    if (pwm_init() != 0)
    {
        fprintf(stderr, "PWM initialization failed\n");
        return 1;
    }

    int failed = 0;

    if (stop_motors())
    {
        failed = 1;
        goto cleanup;
    }

    if (quit)
        goto cleanup;

    printf("Starting motor pulse\n");

    if (pwm_set_duty(0, -duty) != 0 ||
        quit ||
        pwm_set_duty(1, duty) != 0)
    {
        failed = 1;
        goto cleanup;
    }

    struct timespec delay = {
        .tv_sec = 0,
        .tv_nsec = 10000000L
    };

    for (int i = 0; i < 50 && !quit; i++)
        nanosleep(&delay, NULL);

cleanup:

    if (stop_motors())
    {
        fprintf(stderr, "Motor stop command failed\n");
        failed = 1;
    }

    pwm_cleanup();

    printf("Motor test finished.\n");

    return failed;
}
