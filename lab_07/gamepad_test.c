#include <stdio.h>
#include <unistd.h>
#include "gamepad.h"

int main(void)
{
    gamepad_t pad;

    setvbuf(stdout, NULL, _IONBF, 0);

    if (gamepad_open(&pad, "/dev/input/event6") != 0)
    {
        fprintf(stderr, "Gamepad initialization failed\n");
        return 1;
    }

    printf("Gamepad test started\n");
    printf("Press START to exit\n");

    int old_vertical = 99;
    int old_horizontal = 99;
    int old_fast = -1;
    int old_stopped = -1;
    int old_brake = -1;

    while (pad.running)
    {
        if (gamepad_poll(&pad) < 0)
        {
            fprintf(stderr, "Gamepad disconnected\n");
            gamepad_close(&pad);
            return 1;
        }

        if (pad.vertical != old_vertical ||
            pad.horizontal != old_horizontal ||
            pad.fast != old_fast ||
            pad.stopped != old_stopped ||
            pad.brake_held != old_brake)
        {
            printf("Vertical:%2d | Horizontal:%2d | "
                   "Fast:%d | Stop:%d | Brake:%d\n",
                   pad.vertical,
                   pad.horizontal,
                   pad.fast,
                   pad.stopped,
                   pad.brake_held);

            old_vertical = pad.vertical;
            old_horizontal = pad.horizontal;
            old_fast = pad.fast;
            old_stopped = pad.stopped;
            old_brake = pad.brake_held;
        }

        usleep(10000);
    }

    gamepad_close(&pad);

    printf("Gamepad test complete\n");

    return 0;
}
