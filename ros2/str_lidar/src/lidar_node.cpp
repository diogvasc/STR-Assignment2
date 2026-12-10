/* STR - TP2 - Part III (Task 6)
 * Same pipeline as Part II (src/main_threads.c), now fed by ROS 2:
 *   Thread 1 (/velodyne_points subscription callback):
 *       converts sensor_msgs/PointCloud2 -> t_point_cloud + compute_statistics
 *   Thread 2 (pthread): preprocess + classify_points
 *   Thread 3 (pthread): extract_drivable_area + choose_path,
 *       publishes the drivable area as PointCloud2 on topic "output_results"
 * Synchronisation: POSIX semaphores (producer-consumer), as in Part II.
 * Activation: thread 1 runs for every received cloud (~10 Hz in the bag).
 */
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <exception>
#include <pthread.h>
#include <semaphore.h>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"

#include "point_cloud.h"

#define DEADLINE_MS 95.0

using sensor_msgs::msg::PointCloud2;

/* What one thread hands to the next. cloud == nullptr means "finished". */
struct t_slot {
    t_point_cloud *cloud = nullptr;
    t_class *classes = nullptr;   /* only used between threads 2 and 3 */
    long frame = -1;
    double t0 = 0.0;               /* time when thread 1 started this frame */
    std_msgs::msg::Header header;  /* frame_id + stamp of the input cloud */
};

static t_slot slot12, slot23;
/* full = data ready to read; empty = slot free to write */
static sem_t full12, empty12, full23, empty23;
static rclcpp::Publisher<PointCloud2>::SharedPtr publisher;

static double now_ms(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return 1000.0 * (double)t.tv_sec + (double)t.tv_nsec / 1e6;
}

/* ROS SIGINT handling may interrupt sem_wait (EINTR): retry. */
static void wait_sem(sem_t *s)
{
    while (sem_wait(s) == -1 && errno == EINTR) {}
}

/* PointCloud2 -> t_point_cloud (same allocation as read_file, so
 * free_cloud works unchanged). Reads x,y,z through field iterators: the
 * Velodyne cloud also carries intensity/ring, so it is not packed xyz.
 * Skips non-finite points. Returns nullptr if empty/error. */
static t_point_cloud *converter(const PointCloud2 &msg)
{
    size_t n = (size_t)msg.width * msg.height;
    if (n == 0) return nullptr;
    /* throws std::runtime_error if a field is missing: create before allocating */
    sensor_msgs::PointCloud2ConstIterator<float> ix(msg, "x"), iy(msg, "y"), iz(msg, "z");

    t_point_cloud *c = (t_point_cloud *)malloc(sizeof *c);
    if (!c) return nullptr;
    c->npoints = 0;
    c->x = (double *)malloc(n * sizeof(double));
    c->y = (double *)malloc(n * sizeof(double));
    c->z = (double *)malloc(n * sizeof(double));
    if (!c->x || !c->y || !c->z) { free_cloud(c); return nullptr; }

    int k = 0;
    for (size_t i = 0; i < n; ++i, ++ix, ++iy, ++iz) {
        if (!std::isfinite(*ix) || !std::isfinite(*iy) || !std::isfinite(*iz)) continue;
        c->x[k] = *ix; c->y[k] = *iy; c->z[k] = *iz;
        ++k;
    }
    c->npoints = k;
    if (k == 0) { free_cloud(c); return nullptr; }
    return c;
}

/* t_point_cloud -> PointCloud2 (x,y,z float32 only), with the input header. */
static PointCloud2 to_message(const t_point_cloud *area, const std_msgs::msg::Header &h)
{
    PointCloud2 out;
    out.header = h;
    sensor_msgs::PointCloud2Modifier mod(out);
    mod.setPointCloud2FieldsByString(1, "xyz");
    mod.resize(area->npoints);
    out.is_dense = true;
    if (area->npoints > 0) {  /* iterators over empty data are invalid */
        sensor_msgs::PointCloud2Iterator<float> ox(out, "x"), oy(out, "y"), oz(out, "z");
        for (int i = 0; i < area->npoints; ++i, ++ox, ++oy, ++oz) {
            *ox = (float)area->x[i]; *oy = (float)area->y[i]; *oz = (float)area->z[i];
        }
    }
    return out;
}

/* ---------------- Thread 1 (ROS executor callback) ---------------- */
static long frames_received = 0, frames_dropped = 0, frames_dropped_t2 = 0;

static void thread1(const PointCloud2::ConstSharedPtr &msg)
{
    static double previous = -1.0;
    double t0 = now_ms();
    long f = frames_received++;
    if (previous >= 0.0)
        printf("[T1] frame %ld: time since previous activation = %.3f ms\n", f, t0 - previous);
    previous = t0;

    t_point_cloud *cloud = nullptr;
    try {
        cloud = converter(*msg);
    } catch (const std::exception &e) {
        fprintf(stderr, "[T1] frame %ld: invalid message (%s)\n", f, e.what());
        return;
    }
    if (!cloud) {
        fprintf(stderr, "[T1] frame %ld: empty cloud or out of memory, ignored\n", f);
        return;
    }
    compute_statistics(cloud);
    printf("[T1] frame %ld: conversion+statistics = %.3f ms\n", f, now_ms() - t0);
    fflush(stdout);

    /* Never block the executor: if thread 2 has not taken the previous frame
     * yet, this frame is dropped (and counted for the report). */
    if (sem_trywait(&empty12) != 0) {
        ++frames_dropped;
        printf("[T1] frame %ld dropped: pipeline busy\n", f);
        free_cloud(cloud);
        return;
    }
    slot12.cloud = cloud;
    slot12.classes = nullptr;
    slot12.frame = f;
    slot12.t0 = t0;
    slot12.header = msg->header;
    sem_post(&full12);
}

/* ---------------- Thread 2 ---------------- */
static void *thread2(void *)
{
    for (;;) {
        wait_sem(&full12);                  /* wait for data from thread 1 */
        t_slot s = slot12;                  /* take the cloud (we own it now) */
        sem_post(&empty12);                 /* slot 1->2 is free again */

        if (!s.cloud) {                     /* end: forward the message and exit */
            wait_sem(&empty23);
            slot23 = t_slot();
            sem_post(&full23);
            break;
        }

        double start = now_ms();
        preprocess(s.cloud);
        s.classes = classify_points(s.cloud);  /* NULL if the cloud became empty */
        if (!s.classes) {
            fprintf(stderr, "[T2] frame %ld: empty cloud after filters or out of memory, dropped\n", s.frame);
            ++frames_dropped_t2;
            free_cloud(s.cloud);
            continue;
        }
        printf("[T2] frame %ld: preprocessing+classification = %.3f ms\n",
               s.frame, now_ms() - start);
        fflush(stdout);

        wait_sem(&empty23);
        slot23 = s;
        sem_post(&full23);
    }
    return nullptr;
}

/* ---------------- Thread 3 ---------------- */
static void *thread3(void *)
{
    int total = 0, on_time = 0;
    double worst = 0.0;

    for (;;) {
        wait_sem(&full23);
        t_slot s = slot23;
        sem_post(&empty23);

        if (!s.cloud) break;

        double start = now_ms();
        t_point_cloud *area = extract_drivable_area(s.cloud, s.classes);
        t_path path = choose_path(s.cloud, s.classes);

        if (!area) {
            fprintf(stderr, "[T3] frame %ld: error extracting area, frame dropped\n", s.frame);
        } else {
            bool published = false;
            try {
                if (rclcpp::ok()) { publisher->publish(to_message(area, s.header)); published = true; }
            } catch (const std::exception &e) {   /* e.g. context already shut down on Ctrl-C */
                fprintf(stderr, "[T3] frame %ld: publish failed (%s)\n", s.frame, e.what());
            }
            double end = now_ms();
            double latency = end - s.t0;   /* from T1 start to T3 publish */
            if (published) {   /* frames finished after Ctrl-C are not published: keep them out of the stats */
                ++total;
                if (latency < DEADLINE_MS) ++on_time;
                if (latency > worst) worst = latency;
            }
            printf("[T3] frame %ld: area=%d points, valid path=%d (%.0f degrees, %.2f m), "
                   "T3=%.3f ms, frame total=%.3f ms (%s)\n",
                   s.frame, area->npoints, path.valid, path.angle, path.distance,
                   end - start, latency, latency < DEADLINE_MS ? "OK" : "MISSED");
            fflush(stdout);
            free_cloud(area);
        }
        free(s.classes);
        free_cloud(s.cloud);
    }
    printf("\n[T3] %d/%d frames within %.0f ms (worst: %.3f ms).\n",
           on_time, total, DEADLINE_MS, worst);
    return nullptr;
}

/* ---------------- main ---------------- */
int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("str_lidar");

    sem_init(&full12, 0, 0);  sem_init(&empty12, 0, 1);
    sem_init(&full23, 0, 0);  sem_init(&empty23, 0, 1);

    /* Reliable output (default QoS): works with RViz2 and ros2 bag record. */
    publisher = node->create_publisher<PointCloud2>("output_results", 10);

    pthread_t t2, t3;
    if (pthread_create(&t2, nullptr, thread2, nullptr) != 0 ||
        pthread_create(&t3, nullptr, thread3, nullptr) != 0) {
        fprintf(stderr, "error creating threads\n");
        return EXIT_FAILURE;
    }

    /* Sensor input: best-effort, matches both reliable and best-effort publishers. */
    auto sub = node->create_subscription<PointCloud2>(
        "/velodyne_points", rclcpp::SensorDataQoS(),
        [](const PointCloud2::ConstSharedPtr msg) { thread1(msg); });

    printf("str_lidar: waiting for /velodyne_points (Ctrl-C to quit)\n");
    fflush(stdout);
    rclcpp::spin(node);   /* thread 1 runs here until Ctrl-C */

    /* End: final message so threads 2/3 terminate */
    wait_sem(&empty12);
    slot12 = t_slot();
    sem_post(&full12);
    pthread_join(t2, nullptr);
    pthread_join(t3, nullptr);

    printf("[T1] %ld frames received, %ld dropped (pipeline busy), "
           "%ld dropped in T2 (empty cloud).\n",
           frames_received, frames_dropped, frames_dropped_t2);

    sem_destroy(&full12);  sem_destroy(&empty12);
    sem_destroy(&full23);  sem_destroy(&empty23);
    publisher.reset();
    rclcpp::shutdown();
    return EXIT_SUCCESS;
}
