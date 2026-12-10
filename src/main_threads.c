/* STR - TP2 - Part II (Task 5)
 * Three threads chained as a pipeline, one per Part I module:
 *   Thread 1: read_file + compute_statistics
 *   Thread 2: preprocess + classify_points
 *   Thread 3: extract_drivable_area + choose_path
 * Synchronisation: POSIX semaphores (producer-consumer problem).
 * Thread 1 activation: 10 Hz (100 ms), absolute clock.
 */
#define _POSIX_C_SOURCE 200809L
#include <pthread.h>
#include <semaphore.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#include "point_cloud.h"

#define N_FRAMES    30      /* total number of clouds to process */
#define PERIOD_MS  100L    /* 10 Hz */
#define DEADLINE_MS 95.0

static const char *files[] = {
    "data/point_cloud1.txt",
    "data/point_cloud2.txt",
    "data/point_cloud3.txt"
};

/* What one thread hands to the next. cloud == NULL means "finished". */
typedef struct {
    t_point_cloud *cloud;
    t_class *classes;   /* only used between threads 2 and 3 */
    int frame;
    double t0;           /* time when thread 1 started this frame */
} t_slot;

/* Two shared "mailboxes": 1->2 and 2->3 */
static t_slot slot12, slot23;

/* full = data ready to read; empty = slot free to write */
static sem_t full12, empty12, full23, empty23;

static double now_ms(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return 1000.0 * (double)t.tv_sec + (double)t.tv_nsec / 1e6;
}

static void add_ms(struct timespec *t, long ms)
{
    t->tv_nsec += ms * 1000000L;
    while (t->tv_nsec >= 1000000000L) {
        t->tv_nsec -= 1000000000L;
        t->tv_sec += 1;
    }
}

/* ---------------- Thread 1 ---------------- */
static void *thread1(void *arg)
{
    (void)arg;
    struct timespec next_time;
    clock_gettime(CLOCK_MONOTONIC, &next_time);
    double previous = -1.0;

    for (int f = 0; f < N_FRAMES; ++f) {
        /* sleep until the next 100 ms boundary (no drift accumulation) */
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next_time, NULL);
        double t0 = now_ms();
        if (previous >= 0.0)
            printf("[T1] frame %d: time since previous run = %.3f ms\n",
                   f, t0 - previous);
        previous = t0;

        t_point_cloud *cloud = read_file(files[f % 3]);
        if (!cloud) {
            fprintf(stderr, "[T1] error reading %s\n", files[f % 3]);
            break;
        }
        compute_statistics(cloud);
        printf("[T1] frame %d: read+statistics = %.3f ms\n", f, now_ms() - t0);
        fflush(stdout);

        sem_wait(&empty12);                 /* wait for the slot to be free */
        slot12 = (t_slot){cloud, NULL, f, t0};
        sem_post(&full12);                 /* notify thread 2 */

        add_ms(&next_time, PERIOD_MS);
    }

    /* final message: no more frames */
    sem_wait(&empty12);
    slot12 = (t_slot){NULL, NULL, -1, 0.0};
    sem_post(&full12);
    return NULL;
}

/* ---------------- Thread 2 ---------------- */
static void *thread2(void *arg)
{
    (void)arg;
    for (;;) {
        sem_wait(&full12);                 /* wait for data from thread 1 */
        t_slot s = slot12;                  /* take the cloud (we own it now) */
        sem_post(&empty12);                 /* slot 1->2 is free again */

        if (!s.cloud) {                     /* end: forward the message and exit */
            sem_wait(&empty23);
            slot23 = (t_slot){NULL, NULL, -1, 0.0};
            sem_post(&full23);
            break;
        }

        double start = now_ms();
        preprocess(s.cloud);
        t_class *classes = classify_points(s.cloud);
        if (!classes) {
            fprintf(stderr, "[T2] frame %d: classification error, frame dropped\n", s.frame);
            free_cloud(s.cloud);
            continue;
        }
        printf("[T2] frame %d: preprocessing+classification = %.3f ms\n",
               s.frame, now_ms() - start);
        fflush(stdout);

        sem_wait(&empty23);
        slot23 = (t_slot){s.cloud, classes, s.frame, s.t0};
        sem_post(&full23);
    }
    return NULL;
}

/* ---------------- Thread 3 ---------------- */
static void *thread3(void *arg)
{
    (void)arg;
    int total = 0, on_time = 0;

    for (;;) {
        sem_wait(&full23);
        t_slot s = slot23;
        sem_post(&empty23);

        if (!s.cloud) break;

        double start = now_ms();
        t_point_cloud *area = extract_drivable_area(s.cloud, s.classes);
        t_path path = choose_path(s.cloud, s.classes);
        double end = now_ms();

        if (!area) {
            fprintf(stderr, "[T3] frame %d: error extracting area, frame dropped\n", s.frame);
        } else {
            double latency = end - s.t0;   /* from T1 start to T3 end */
            ++total;
            if (latency < DEADLINE_MS) ++on_time;
            printf("[T3] frame %d: area=%d points, valid path=%d, T3=%.3f ms, "
                   "frame total=%.3f ms (%s)\n",
                   s.frame, area->npoints, path.valid, end - start, latency,
                   latency < DEADLINE_MS ? "OK" : "MISSED");
            fflush(stdout);
            free_cloud(area);
        }
        free(s.classes);
        free_cloud(s.cloud);
    }
    printf("\n[T3] %d/%d frames within %.0f ms.\n", on_time, total, DEADLINE_MS);
    return NULL;
}

/* ---------------- main ---------------- */
int main(void)
{
    sem_init(&full12, 0, 0);  sem_init(&empty12, 0, 1);
    sem_init(&full23, 0, 0);  sem_init(&empty23, 0, 1);

    pthread_t t1, t2, t3;
    pthread_create(&t1, NULL, thread1, NULL);
    pthread_create(&t2, NULL, thread2, NULL);
    pthread_create(&t3, NULL, thread3, NULL);

    pthread_join(t1, NULL);
    pthread_join(t2, NULL);
    pthread_join(t3, NULL);

    sem_destroy(&full12);  sem_destroy(&empty12);
    sem_destroy(&full23);  sem_destroy(&empty23);
    return EXIT_SUCCESS;
}
