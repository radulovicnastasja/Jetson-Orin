#ifndef VISION_H
#define VISION_H

#include <stdint.h>
#include <stddef.h>

typedef struct
{
    double red;
    double green;
    double avg[3];

    double speed;
    double turn;

    const char *color;

} Vision;

void detect(Vision *v,
            const uint8_t *rgb,
            size_t pixels,
            double threshold);

#endif