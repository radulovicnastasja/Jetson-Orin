#include "speed_estimator.h"
#include "encoder.h"

#include <math.h>
#include <string.h>

void speed_est_init(speed_est_t *s, int encoder_id, int sign,
                    double window_s, double loop_rate_hz)
{
    memset(s, 0, sizeof(*s));
    s->encoder_id = encoder_id;
    s->sign = (sign >= 0) ? 1 : -1;

    int n = (int)lround(window_s * loop_rate_hz) + 1;
    if (n < 2)
        n = 2;
    if (n > SPEED_EST_MAX_SAMPLES)
        n = SPEED_EST_MAX_SAMPLES;
    s->n = n;
}

double speed_est_update(speed_est_t *s, double t_s)
{
    long c = encoder_get_count(s->encoder_id);
    s->last_count = c;

    s->count[s->head] = c;
    s->t[s->head] = t_s;

    /* oldest sample still in the ring buffer */
    int oldest;
    if (s->filled + 1 < s->n) {
        s->filled++;
        oldest = 0;
    } else {
        oldest = (s->head + 1) % s->n;
    }

    double dt = t_s - s->t[oldest];
    if (s->filled > 0 && dt > 1e-6) {
        double edges_per_s = (double)(c - s->count[oldest]) / dt;
        s->speed = s->sign * ENCODER_SPEED_SCALE * edges_per_s;
    } else {
        s->speed = 0.0;
    }

    s->head = (s->head + 1) % s->n;
    return s->speed;
}
