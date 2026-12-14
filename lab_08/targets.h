#ifndef TARGETS_H
#define TARGETS_H

#include <string.h>
#include <math.h>

typedef struct
{
    double speed;
    double turn;
    const char *word;
    unsigned int seq;
} Target;

static inline int accept_word(Target *t, const char *s)
{
    static const char *words[] = {
        "forward", "reverse", "left",
        "right", "fast", "slow", "stop"
    };

    int i = 0;

    while (i < 7 && strcmp(words[i], s) != 0)
        i++;

    switch (i)
    {
        case 0:
            t->speed = 50.0;
            break;

        case 1:
            t->speed = -50.0;
            break;

        case 2:
            t->turn = -0.030;
            break;

        case 3:
            t->turn = 0.030;
            break;

        case 4:
            if (t->speed != 0)
            {
                t->speed = copysign(
                    fmin(100.0, fabs(t->speed) + 20.0),
                    t->speed);
            }
            break;

        case 5:
            t->speed *= 0.50;
            break;

        case 6:
            t->speed = 0.0;
            t->turn = 0.0;
            break;

        default:
            return 0;
    }

    t->word = words[i];
    t->seq++;

    return 1;
}

#endif