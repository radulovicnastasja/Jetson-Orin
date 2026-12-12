#define _DEFAULT_SOURCE

#include <stdio.h>
#include <math.h>
#include <unistd.h>
#include "imu.h"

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

int main(void)
{
    setbuf(stdout, NULL);

    if (imu_init() != 0)
        return 1;

    sleep(2);

    printf("\nLAB 07 - PITCH CALIBRATION\n");
    printf("MOTORS DISABLED\n");
    printf("Position robot upright.\n");
    printf("Press ENTER when ready.\n");

    getchar();

    double sum = 0.0;
    double sum_sq = 0.0;
    double minimum = 180.0;
    double maximum = -180.0;

    int samples = 500;

    for (int i = 0; i < samples; i++)
    {
        double pitch = normalized_pitch(get_imu_pitch());

        if (!isfinite(pitch))
        {
            fprintf(stderr, "IMU read failed\n");
            imu_cleanup();
            return 1;
        }

        sum += pitch;
        sum_sq += pitch * pitch;

        if (pitch < minimum)
            minimum = pitch;

        if (pitch > maximum)
            maximum = pitch;

        if (i % 10 == 0)
        {
            printf("\rPitch: %+7.3f | Average: %+7.3f",
                   pitch, sum / (i + 1));
        }

        usleep(10000);
    }

    double mean = sum / samples;
    double variance = sum_sq / samples - mean * mean;
    double deviation = sqrt(fmax(0.0, variance));

    printf("\n\n===== CALIBRATION RESULTS =====\n");
    printf("Average pitch:      %+.4f deg\n", mean);
    printf("Minimum pitch:      %+.4f deg\n", minimum);
    printf("Maximum pitch:      %+.4f deg\n", maximum);
    printf("Standard deviation: %.4f deg\n", deviation);
    printf("Pitch range:        %.4f deg\n", maximum - minimum);
    printf("===============================\n");

    imu_cleanup();

    return 0;
}
