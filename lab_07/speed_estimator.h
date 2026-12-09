#ifndef SPEED_ESTIMATOR_H
#define SPEED_ESTIMATOR_H

/*
 * Wheel speed from encoder counts and real elapsed (monotonic) time.
 *
 * encoder.c counts every accepted edge of channel A (+1 / -1 by direction).
 * Its own encoder_get_speed() returns 68220200/4/delta_ns = 0.01705505 * edges/s
 * and never decays to zero when a wheel stops. We keep the SAME units (the
 * Lab 06 "pulses/s" speed units, so Lab 06 speed levels 15/40 still apply)
 * but compute them as  scale * (count_now - count_old) / (t_now - t_old)
 * over a sliding window, which does go to zero when the wheel stops.
 */
#define ENCODER_SPEED_SCALE 0.01705505   /* speed units per (edge/s) */

#define SPEED_EST_MAX_SAMPLES 256

typedef struct {
    int encoder_id;   /* 0 or 1 (encoder.c index)               */
    int sign;         /* +1/-1 so that forward motion is positive */
    int n;            /* window length in samples               */
    int head;
    int filled;
    long count[SPEED_EST_MAX_SAMPLES];
    double t[SPEED_EST_MAX_SAMPLES];
    double speed;     /* latest estimate, forward-positive       */
    long last_count;  /* raw count (no sign applied)             */
} speed_est_t;

void speed_est_init(speed_est_t *s, int encoder_id, int sign,
                    double window_s, double loop_rate_hz);

/* Sample encoder count at time t_s (seconds, monotonic). Returns speed. */
double speed_est_update(speed_est_t *s, double t_s);

#endif
