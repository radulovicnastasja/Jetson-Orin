#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <math.h>
#include "vision.h"

#define WIDTH 640
#define HEIGHT 360
#define CHANNELS 3
#define DEFAULT_THRESHOLD 5.0

int main(int argc, char *argv[])
{
    /* RGB frame buffer */

    static uint8_t frame[WIDTH * HEIGHT * CHANNELS];

    /* Initialize vision state */

    Vision v = {0};

    double threshold = DEFAULT_THRESHOLD;

    /* Optional threshold argument */

    if (argc > 1)
    {
        threshold = atof(argv[1]);

        if (!isfinite(threshold) ||
            threshold <= 0.0 ||
            threshold >= 100.0)
        {
            fprintf(stderr, "Invalid detection threshold\n");
            return 1;
        }
    }

    size_t bytes_read;

    /* Continuously receive RGB frames */

    while ((bytes_read = fread(frame,
                               1,
                               sizeof(frame),
                               stdin)) == sizeof(frame))
    {
        /* Process camera frame */

        detect(&v, frame, WIDTH * HEIGHT, threshold);

        /* Display detection results */

        printf("RGB %.1f %.1f %.1f | "
               "red %.2f%% green %.2f%% | "
               "%s | speed %.2f turn %.2f\n",
               v.avg[0],
               v.avg[1],
               v.avg[2],
               v.red,
               v.green,
               v.color,
               v.speed,
               v.turn);

        fflush(stdout);
    }

    if (bytes_read != 0 || ferror(stdin))
    {
        fprintf(stderr, "Error reading camera frame\n");
        return 1;
    }

    return 0;
}