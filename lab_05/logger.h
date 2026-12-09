#ifndef LOGGER_H
#define LOGGER_H

/*
 * Non-blocking data logger for the 1 ms balance loop.
 *
 * Producer: the control thread calls logger_push() every loop. It is
 * lock-free and wait-free: no malloc, no printf, no file I/O, no mutex.
 * Consumer: a low-priority writer thread drains a preallocated SPSC ring
 * buffer into logs/run_<YYYYMMDD_HHMMSS>_<mode>_kp<v>_ki<v>_kd<v>.csv.
 */

/* Record one sample every LOGGER_DECIMATION control loops (5 -> 200 Hz). */
#define LOGGER_DECIMATION 5

/* Ring capacity in samples; must be a power of two. 8192 = ~41 s at 200 Hz. */
#define LOGGER_RING_SIZE 8192

/* Directory the CSV files go into (created if missing). */
#define LOGGER_DIR "logs"

typedef struct {
    int    enabled;      /* 1 = controller driving the motors */
    double pitch_deg;    /* normalized pitch */
    double error_deg;    /* target - pitch */
    double rpm0, rpm1;
    double duty0, duty1; /* after clamp to +/-MAX_DUTY and motor sign */
    double kp, ki, kd;
    double p_term, i_term, d_term;
} logger_sample_t;

/* Start the writer thread. Call once from main() before the control thread. */
int  logger_init(void);

/* Control thread only. Copies *s into the ring if recording and this is a
 * decimated loop; never blocks. Timestamp is added here. */
void logger_push(const logger_sample_t *s);

/* GUI thread. Opens a new CSV named from the given gains and starts
 * recording; stops any recording in progress first. Returns 0 on success. */
int  logger_start(double kp, double ki, double kd);

/* GUI thread. Stops recording; the writer flushes and closes the file. */
void logger_stop(void);

int    logger_is_recording(void);
double logger_elapsed_s(void);              /* 0 if not recording */
const char *logger_current_file(void);      /* GUI thread only */

/* Stop recording, drain the buffer, close the file, join the writer and
 * print the total number of dropped samples. Safe to call more than once. */
void logger_shutdown(void);

#endif
