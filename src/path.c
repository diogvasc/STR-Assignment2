#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "point_cloud.h"

#define PI 3.141592653589793
#define HALF_WIDTH 1.20
#define CAR_FRONT 2.0
#define FRONT_MARGIN 0.30

#define MAX_ANGLE 30
#define ANGLE_STEP 5

#define MAX_DISTANCE 15.0
#define INTERVAL_SIZE 2.0
#define NUM_INTERVALS 8

#define MIN_DISTANCE 2.0


#define N_Y_STRIPS 100
#define SIDE 10.0
#define STRIP_STEP 0.2

static int lateral_strip(double y)
{
    int j=(int)floor((y+SIDE)/STRIP_STEP);
    if (j==N_Y_STRIPS && y<=SIDE) j=N_Y_STRIPS-1;
    return j;
}

static void strip_limits(const t_point_cloud *cloud, const t_class *classes, double limit[N_Y_STRIPS])
{
    for (int j=0; j<N_Y_STRIPS; ++j) limit[j]=30.0;
    for (int i=0; i<cloud->npoints; ++i) {
        int j=lateral_strip(cloud->y[i]);
        if (j<0 || j>=N_Y_STRIPS || classes[i]==GROUND) continue;
        double cutoff=cloud->x[i]-FRONT_MARGIN;
        if (cutoff<limit[j]) limit[j]=cutoff;
    }
}

static int reachable_ground(const t_point_cloud *cloud, const t_class *classes, const double limit[N_Y_STRIPS], int i)
{
    int j=lateral_strip(cloud->y[i]);
    return j>=0 && j<N_Y_STRIPS && classes[i]==GROUND && cloud->x[i]<limit[j];
}

static double evaluate_path(
    const t_point_cloud *cloud,
    const t_class *classes,
    double angle, const double limits[N_Y_STRIPS])
{
    double rad = angle * PI / 180.0;

    double c = cos(rad);
    double s = sin(rad);

    double limit = MAX_DISTANCE;

    int ground[NUM_INTERVALS][3] = {{0}};
    double farthest[NUM_INTERVALS][3] = {{0}};

    for (int i = 0; i < cloud->npoints; i++) {

        double x = cloud->x[i];
        double y = cloud->y[i];

        double d = x * c + y * s;
        double l = -x * s + y * c;

        if (d < 0 || fabs(l) > HALF_WIDTH)
            continue;

        if (classes[i] != GROUND) {

            double distance =
                d - CAR_FRONT - FRONT_MARGIN;

            if (distance < limit)
                limit = distance;

        } else if (reachable_ground(cloud, classes, limits, i)) {

            double advance = d - CAR_FRONT;

            if (advance >= 0 &&
                advance < MAX_DISTANCE) {

                int interval =
                    (int)(advance / INTERVAL_SIZE);

                if (interval < NUM_INTERVALS) {
                    int band = (int)((l + HALF_WIDTH) / (2 * HALF_WIDTH / 3));
                    if (band > 2) band = 2;
                    ground[interval][band]++;
                    if (advance > farthest[interval][band])
                        farthest[interval][band] = advance;
                }
            }
        }
    }

    double ground_distance = 0.0;

    for (int j = 0; j < NUM_INTERVALS; j++) {

        if (ground[j][0] < 2 || ground[j][1] < 2 || ground[j][2] < 2)
            break;

        ground_distance = fmin(farthest[j][0], fmin(farthest[j][1], farthest[j][2]));
    }

    if (ground_distance < limit)
        limit = ground_distance;

    if (limit < 0)
        limit = 0;

    return limit;
}


t_path choose_path(
    const t_point_cloud *cloud,
    const t_class *classes)
{
    t_path best = {0};

    double best_score = -1.0;

    if (cloud == NULL || classes == NULL)
        return best;

    double limits[N_Y_STRIPS];
    strip_limits(cloud, classes, limits);
    printf("\n--- Path evaluation ---\n");

    printf("Angle\tDistance\tScore\n");

    for (int ang = -MAX_ANGLE;
         ang <= MAX_ANGLE;
         ang += ANGLE_STEP) {

        double distance =
            evaluate_path(cloud, classes, ang, limits);

        double score =
            distance - 0.02 * fabs((double)ang);

        printf("%+d\t%.3f m\t\t%.3f\n",
               ang, distance, score);

        if (distance < MIN_DISTANCE)
            continue;

        if (score > best_score) {

            best_score = score;

            best.angle = ang;
            best.distance = distance;
            best.valid = 1;
        }
    }

    printf("\n--- Chosen path ---\n");

    if (!best.valid) {

        printf("No valid path found.\n");
        printf("Decision: STOP\n");

        return best;
    }

    double rad = best.angle * PI / 180.0;

    best.x_final =
        best.distance * cos(rad);

    best.y_final =
        best.distance * sin(rad);

    printf("Angle: %.2f degrees\n", best.angle);

    printf("Distance: %.3f m\n", best.distance);

    printf("Final position: (%.3f, %.3f)\n",
           best.x_final, best.y_final);

    return best;
}

// Task 3: cloud of reachable ground points, using 0.20 m longitudinal strips.
t_point_cloud *extract_drivable_area(const t_point_cloud *cloud, const t_class *classes)
{
    if (!cloud || !classes) return NULL;
    double limit[N_Y_STRIPS];
    strip_limits(cloud, classes, limit);
    int n=0;
    for (int i=0; i<cloud->npoints; ++i) {
        if (reachable_ground(cloud, classes, limit, i)) ++n;
    }
    t_point_cloud *area=calloc(1,sizeof *area);
    if (!area) return NULL;
    area->npoints=n;
    if (!n) return area;
    area->x=malloc((size_t)n*sizeof *area->x);
    area->y=malloc((size_t)n*sizeof *area->y);
    area->z=malloc((size_t)n*sizeof *area->z);
    if (!area->x || !area->y || !area->z) { free_cloud(area); return NULL; }
    int k=0;
    for (int i=0; i<cloud->npoints; ++i) {
        if (reachable_ground(cloud, classes, limit, i)) {
            area->x[k]=cloud->x[i]; area->y[k]=cloud->y[i]; area->z[k++]=cloud->z[i];
        }
    }
    return area;
}
