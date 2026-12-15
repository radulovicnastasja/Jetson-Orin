#include "vision.h"

void detect(Vision *v,
            const uint8_t *rgb,
            size_t pixels,
            double threshold)
{
    if (pixels == 0)
        return;

    uint64_t rsum = 0;
    uint64_t gsum = 0;
    uint64_t bsum = 0;

    size_t red_count = 0;
    size_t green_count = 0;

    /* Process each RGB pixel */

    for (size_t i = 0; i < pixels; i++)
    {
        uint8_t r = rgb[3 * i + 0];
        uint8_t g = rgb[3 * i + 1];
        uint8_t b = rgb[3 * i + 2];

        rsum += r;
        gsum += g;
        bsum += b;

        /* Red pixel detection */

if (r > 70 &&
    r > (1.20 * g) &&
    r > (1.20 * b) &&
    (r - g) > 20 &&
    (r - b) > 20)
{
    red_count++;
}

        /* Green pixel detection */

if (g > 70 &&
    g > (1.15 * r) &&
    g > (1.15 * b) &&
    (g - r) > 15 &&
    (g - b) > 15)
{
    green_count++;
}
    }

    /* Calculate average RGB values */

    v->avg[0] = (double)rsum / pixels;
    v->avg[1] = (double)gsum / pixels;
    v->avg[2] = (double)bsum / pixels;

    /* Calculate color percentages */

    v->red = 100.0 * red_count / pixels;
    v->green = 100.0 * green_count / pixels;

    /* Apply detection threshold */

    int red_detected = (v->red > threshold);
    int green_detected = (v->green > threshold);

    /* Process color commands */

    if (red_detected && green_detected)
    {
        /* Invalid combination */
        v->color = "BOTH";
    }
    else if (red_detected)
    {
        /* Stop robot */
        v->color = "RED";
        v->speed = 0.0;
        v->turn = 0.0;
    }
    else if (green_detected)
    {
        /* Move forward */
        v->color = "GREEN";
        v->speed = 0.25;
        v->turn = 0.0;
    }
    else
    {
        /* Maintain previous command */
        v->color = "NONE";
    }
}