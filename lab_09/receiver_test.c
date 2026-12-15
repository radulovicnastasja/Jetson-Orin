#define _POSIX_C_SOURCE 200809L

#include <stdio.h>
#include <stdlib.h>
#include <signal.h>
#include <time.h>

#include "vision_receiver.h"

static volatile sig_atomic_t running = 1;

static void stop_handler(int sig)
{
    (void)sig;
    running = 0;
}

int main(void)
{
    VisionTarget target = {0};

    signal(SIGINT, stop_handler);

    printf("\nLAB 09 - UDP VISION TEST\n");
    printf("Motors disabled\n");
    printf("Press Ctrl+C to stop\n\n");

    if (vision_receiver_start() != 0)
    {
        printf("Receiver initialization failed\n");
        return 1;
    }

    vision_receiver_enable();

    struct timespec delay =
    {
        .tv_sec = 0,
        .tv_nsec = 10000000L
    };

    int counter = 0;

    while (running)
    {
        if (vision_receiver_read(&target) != 0)
        {
            printf("Receiver error\n");
            break;
        }

        /* Display results five times per second */

        if (counter % 20 == 0)
        {
            printf(
                "RED: %6.2f%% | "
                "GREEN: %6.2f%% | "
                "COLOR: %-8s | "
                "SPEED: %6.2f | "
                "TURN: %6.3f | "
                "SEQ: %u\n",
                target.red_percent,
                target.green_percent,
                target.color,
                target.speed,
                target.turn,
                target.seq
            );

            fflush(stdout);
        }

        counter++;

        nanosleep(&delay, NULL);
    }

    vision_receiver_end();

    printf("Test completed\n");

    return 0;
}