/*
 * logger.c - lock-free SPSC ring buffer logger for the Lab 05 balance loop.
 *
 * Threads:
 *   control thread (producer): logger_push()           - never blocks
 *   GUI thread:                logger_start()/stop()    - opens files
 *   writer thread (consumer):  drains ring -> CSV       - SCHED_IDLE
 *
 * Every slot carries the "generation" (recording number) it belongs to, so a
 * sample pushed in the microseconds around a Stop/Start can never end up in
 * the wrong file: the writer only writes a slot whose generation matches the
 * file it has open.
 */
#define _GNU_SOURCE
#include "logger.h"

#include <errno.h>
#include <pthread.h>
#include <sched.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>

#if (LOGGER_RING_SIZE & (LOGGER_RING_SIZE - 1)) != 0
#error "LOGGER_RING_SIZE must be a power of two"
#endif

#define WRITER_PERIOD_NS 20000000L /* drain every 20 ms */

typedef struct {
    unsigned gen;
    double t_s;
    logger_sample_t s;
} slot_t;

/* ---- shared between producer and consumer (lock-free) ---- */
static slot_t ring[LOGGER_RING_SIZE];          /* preallocated, static */
static atomic_size_t head = 0;                 /* written only by producer */
static atomic_size_t tail = 0;                 /* written only by consumer */
static atomic_uint active_gen = 0;             /* 0 = not recording */
static atomic_llong t0_ns = 0;                 /* recording start time */
static atomic_uint_fast64_t dropped = 0;       /* ring-full drops */

/* ---- producer-private ---- */
static unsigned decim_counter = 0;

/* ---- GUI <-> writer commands (mutex; never touched by producer) ---- */
static pthread_mutex_t cmd_lock = PTHREAD_MUTEX_INITIALIZER;
static FILE *pending_file = NULL;
static unsigned pending_gen = 0;
static unsigned close_gen = 0;
static int quit_requested = 0;

static pthread_t writer_thread;
static int writer_running = 0;

/* ---- GUI-thread private ---- */
static unsigned next_gen = 0;
static char current_name[256] = "";
static uint_fast64_t dropped_at_start = 0;

static long long now_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts); /* vDSO: no syscall, no blocking */
    return (long long)ts.tv_sec * 1000000000LL + ts.tv_nsec;
}

/* =================== producer (control thread) =================== */

void logger_push(const logger_sample_t *s)
{
    unsigned gen = atomic_load_explicit(&active_gen, memory_order_acquire);
    if (gen == 0) {
        decim_counter = LOGGER_DECIMATION - 1; /* first loop after start logs */
        return;
    }
    if (++decim_counter < LOGGER_DECIMATION) return;
    decim_counter = 0;

    size_t h = atomic_load_explicit(&head, memory_order_relaxed);
    size_t t = atomic_load_explicit(&tail, memory_order_acquire);
    if (h - t >= LOGGER_RING_SIZE) {             /* full: drop, never wait */
        atomic_fetch_add_explicit(&dropped, 1, memory_order_relaxed);
        return;
    }
    slot_t *slot = &ring[h & (LOGGER_RING_SIZE - 1)];
    slot->gen = gen;
    slot->t_s = (now_ns() - atomic_load_explicit(&t0_ns, memory_order_relaxed)) * 1e-9;
    slot->s = *s;
    /* Publish: the slot contents become visible before the new head. */
    atomic_store_explicit(&head, h + 1, memory_order_release);
}

/* =================== consumer (writer thread) =================== */

static void write_row(FILE *f, const slot_t *x)
{
    const logger_sample_t *s = &x->s;
    fprintf(f, "%.4f,%d,%.4f,%.4f,%.2f,%.2f,%.4f,%.4f,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g\n",
            x->t_s, s->enabled, s->pitch_deg, s->error_deg, s->rpm0, s->rpm1,
            s->duty0, s->duty1, s->kp, s->ki, s->kd, s->p_term, s->i_term, s->d_term);
}

/* Caller holds cmd_lock. Switch to the file the GUI queued. */
static void adopt_pending_locked(FILE **f, unsigned *cur)
{
    if (!pending_file) return;
    if (*f) fclose(*f);
    *f = pending_file;
    *cur = pending_gen;
    pending_file = NULL;
}

static void drain(FILE **f, unsigned *cur)
{
    size_t t = atomic_load_explicit(&tail, memory_order_relaxed);
    size_t h = atomic_load_explicit(&head, memory_order_acquire);
    for (; t != h; t++) {
        slot_t *x = &ring[t & (LOGGER_RING_SIZE - 1)];
        if (x->gen != *cur) {
            pthread_mutex_lock(&cmd_lock);
            if (pending_file && pending_gen == x->gen) adopt_pending_locked(f, cur);
            pthread_mutex_unlock(&cmd_lock);
        }
        if (x->gen == *cur && *f) write_row(*f, x);
        /* else: straggler from a finished recording - discard */
        atomic_store_explicit(&tail, t + 1, memory_order_release);
    }
}

static void *writer_main(void *arg)
{
    (void)arg;
    struct sched_param sp = {0};
    pthread_setschedparam(pthread_self(), SCHED_IDLE, &sp); /* lowest priority */

    FILE *f = NULL;
    unsigned cur = 0;
    for (;;) {
        pthread_mutex_lock(&cmd_lock);
        int quit = quit_requested;
        pthread_mutex_unlock(&cmd_lock);

        drain(&f, &cur);

        pthread_mutex_lock(&cmd_lock);
        if (close_gen != 0 && close_gen == cur) {
            if (f) fclose(f);
            f = NULL;
            close_gen = 0;
        }
        adopt_pending_locked(&f, &cur); /* new recording with no samples yet */
        pthread_mutex_unlock(&cmd_lock);

        if (quit) break; /* quit was read before the final drain */
        struct timespec d = {0, WRITER_PERIOD_NS};
        nanosleep(&d, NULL);
    }
    if (f) fclose(f);
    return NULL;
}

/* =================== GUI / main thread API =================== */

int logger_init(void)
{
    if (writer_running) return 0;
    if (pthread_create(&writer_thread, NULL, writer_main, NULL) != 0) {
        perror("logger: writer thread");
        return -1;
    }
    writer_running = 1;
    return 0;
}

static const char *mode_label(double kp, double ki, double kd)
{
    if (kd > 0.0) return ki > 0.0 ? "PID" : "PD";
    if (ki > 0.0) return "PI";
    if (kp > 0.0) return "P";
    return "OFF";
}

int logger_start(double kp, double ki, double kd)
{
    if (!writer_running) return -1;
    logger_stop();

    if (mkdir(LOGGER_DIR, 0775) != 0 && errno != EEXIST) {
        perror("logger: mkdir " LOGGER_DIR);
        return -1;
    }
    char stamp[32];
    time_t wall = time(NULL);
    struct tm tmv;
    strftime(stamp, sizeof stamp, "%Y%m%d_%H%M%S", localtime_r(&wall, &tmv));
    snprintf(current_name, sizeof current_name, "%s/run_%s_%s_kp%g_ki%g_kd%g.csv",
             LOGGER_DIR, stamp, mode_label(kp, ki, kd), kp, ki, kd);

    FILE *f = fopen(current_name, "w");
    if (!f) {
        perror(current_name);
        current_name[0] = '\0';
        return -1;
    }
    setvbuf(f, NULL, _IOFBF, 64 * 1024);
    fputs("t_s,enabled,pitch_deg,error_deg,rpm0,rpm1,duty0,duty1,"
          "kp,ki,kd,p_term,i_term,d_term\n", f);

    unsigned gen = ++next_gen;
    if (gen == 0) gen = ++next_gen; /* 0 means "off" */

    pthread_mutex_lock(&cmd_lock);
    if (pending_file) fclose(pending_file); /* never adopted; can't happen normally */
    pending_file = f;
    pending_gen = gen;
    pthread_mutex_unlock(&cmd_lock);

    dropped_at_start = atomic_load(&dropped);
    atomic_store_explicit(&t0_ns, now_ns(), memory_order_relaxed);
    atomic_store_explicit(&active_gen, gen, memory_order_release); /* go */
    printf("Recording to %s\n", current_name);
    return 0;
}

void logger_stop(void)
{
    unsigned gen = atomic_exchange(&active_gen, 0);
    if (gen == 0) return;
    /* Give a push already in flight (< 1 us) time to publish before the
     * writer closes; any later straggler is discarded by generation. */
    struct timespec d = {0, 2000000L};
    nanosleep(&d, NULL);

    pthread_mutex_lock(&cmd_lock);
    close_gen = gen;
    pthread_mutex_unlock(&cmd_lock);

    unsigned long long n = atomic_load(&dropped) - dropped_at_start;
    printf("Recording stopped: %s (%llu samples dropped)\n", current_name, n);
}

int logger_is_recording(void)
{
    return atomic_load(&active_gen) != 0;
}

double logger_elapsed_s(void)
{
    if (!logger_is_recording()) return 0.0;
    return (now_ns() - atomic_load(&t0_ns)) * 1e-9;
}

const char *logger_current_file(void)
{
    return current_name;
}

void logger_shutdown(void)
{
    if (!writer_running) return;
    logger_stop();
    pthread_mutex_lock(&cmd_lock);
    quit_requested = 1;
    pthread_mutex_unlock(&cmd_lock);
    pthread_join(writer_thread, NULL);
    writer_running = 0;
    printf("Logger closed: %llu samples dropped in total\n",
           (unsigned long long)atomic_load(&dropped));
}
