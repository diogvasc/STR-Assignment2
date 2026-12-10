#define _POSIX_C_SOURCE 200809L
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#include "point_cloud.h"

#define DEADLINE_MS 95.0

static double now_ms(void)
{
    struct timespec t;
    if (clock_gettime(CLOCK_MONOTONIC, &t) != 0) {
        perror("clock_gettime");
        exit(EXIT_FAILURE);
    }
    return 1000.0 * (double)t.tv_sec + (double)t.tv_nsec / 1e6;
}

static int save_results(int n, const t_point_cloud *cloud,
                              const t_class *classes,
                              const t_point_cloud *area, t_path path)
{
    char name[100];
    snprintf(name, sizeof name, "results/classification%d.txt", n);
    FILE *f = fopen(name, "w");
    if (!f) return -1;
    for (int j = 0; j < cloud->npoints; ++j)
        fprintf(f, "%.6f %.6f %.6f %d\n", cloud->x[j], cloud->y[j], cloud->z[j], classes[j]);
    int err = ferror(f);
    if (fclose(f) != 0 || err) return -1;

    snprintf(name, sizeof name, "results/drivable_area%d.txt", n);
    f = fopen(name, "w");
    if (!f) return -1;
    for (int j = 0; j < area->npoints; ++j)
        fprintf(f, "%.6f %.6f %.6f\n", area->x[j], area->y[j], area->z[j]);
    err = ferror(f);
    if (fclose(f) != 0 || err) return -1;

    snprintf(name, sizeof name, "results/path%d.txt", n);
    f = fopen(name, "w");
    if (!f) return -1;
    fprintf(f, "%d %.6f %.6f %.6f %.6f\n", path.valid, path.angle,
            path.distance, path.x_final, path.y_final);
    err = ferror(f);
    return (fclose(f) != 0 || err) ? -1 : 0;
}

int main(void)
{
    const char *files[] = {"data/point_cloud1.txt", "data/point_cloud2.txt", "data/point_cloud3.txt"};
    FILE *times = fopen("results/times.csv", "w");
    if (!times) { perror("results/times.csv"); return EXIT_FAILURE; }
    fprintf(times, "cloud,t1_ms,t2_ms,t3_ms,total_ms,deadline_ok\n");
    int failures = 0;
    for (int i = 0; i < 3; ++i) {
        printf("\n====================================\nFile: %s\n====================================\n", files[i]);
        fflush(stdout);
        // Task 4: elapsed time of each module
        double start = now_ms();
        t_point_cloud *cloud = read_file(files[i]);
        if (!cloud) { fclose(times); return EXIT_FAILURE; }
        compute_statistics(cloud);
        fflush(stdout);
        double end1 = now_ms();

        preprocess(cloud);
        t_class *classes = classify_points(cloud);
        if (!classes) { free_cloud(cloud); fclose(times); return EXIT_FAILURE; }
        fflush(stdout);
        double end2 = now_ms();

        t_point_cloud *area = extract_drivable_area(cloud, classes);
        if (!area) { free(classes); free_cloud(cloud); fclose(times); return EXIT_FAILURE; }
        printf("Drivable area points: %d\n", area->npoints);
        t_path path = choose_path(cloud, classes);
        fflush(stdout);
        double end3 = now_ms();

        double t1 = end1 - start, t2 = end2 - end1, t3 = end3 - end2;
        double total = end3 - start;
        int ok = total < DEADLINE_MS;
        failures += !ok;
        printf("\n--- Task 4: execution times ---\n");
        printf("Module 1 (read + statistics): %.6f ms\n", t1);
        printf("Module 2 (filters + classification): %.6f ms\n", t2);
        printf("Module 3 (area + path): %.6f ms\n", t3);
        printf("Total: %.6f ms | Deadline < 95 ms: %s\n", total, ok ? "MET" : "MISSED");
        fprintf(times, "%d,%.9f,%.9f,%.9f,%.9f,%d\n", i+1, t1, t2, t3, total, ok);

        int err = save_results(i+1, cloud, classes, area, path);
        free_cloud(area);
        free(classes);
        free_cloud(cloud);
        if (err) { perror("save_results"); fclose(times); return EXIT_FAILURE; }
    }
    int err = ferror(times);
    if (fclose(times) != 0 || err) return EXIT_FAILURE;
    printf("\nDeadline: %d/3 clouds within 95 ms in this run.\n", 3-failures);

    return EXIT_SUCCESS;
}
