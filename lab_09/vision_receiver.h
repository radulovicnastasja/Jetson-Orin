#ifndef VISION_RECEIVER_H
#define VISION_RECEIVER_H

#include <stdint.h>

typedef struct
{
    double red_percent;
    double green_percent;

    double speed;
    double turn;

    char color[16];

    unsigned int seq;

} VisionTarget;

int vision_receiver_start(void);

void vision_receiver_enable(void);

int vision_receiver_read(VisionTarget *target);

void vision_receiver_end(void);

#endif