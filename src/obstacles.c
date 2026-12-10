#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <float.h>
#include "point_cloud.h"

#define X_MAX 30.0
#define Y_MAX 10.0

#define CAR_LENGTH 4.0
#define CAR_WIDTH 2.0

#define Z_TOLERANCE 0.15
#define MAX_SLOPE 0.25
#define NUM_X_STRIPS 30
#define MIN_POINTS 5


#define GRID_STEP 0.5
#define NX_GRID 60
#define NY_GRID 41
#define Z_OUTLIER 1.5

static void remove_point(t_point_cloud *cloud, int i)
{
    int last = --cloud->npoints;
    cloud->x[i] = cloud->x[last];
    cloud->y[i] = cloud->y[last];
    cloud->z[i] = cloud->z[last];
}

static int inside_box(const t_box *b, double x, double y, double z)
{
    return b->active && x >= b->xmin && x <= b->xmax &&
           y >= b->ymin && y <= b->ymax && z >= b->zmin && z <= b->zmax;
}

static int filter_outliers(t_point_cloud *cloud)
{
    int n = cloud->npoints;
    if (!n) return 0;
    int head[NX_GRID][NY_GRID];
    int *next_idx = malloc((size_t)n * sizeof *next_idx);
    unsigned char *to_delete = calloc((size_t)n, 1);
    if (!next_idx || !to_delete) {
        free(next_idx); free(to_delete);
        fprintf(stderr, "Out of memory for outlier filter; points kept.\n");
        return -1;
    }
    for (int a=0; a<NX_GRID; ++a)
        for (int b=0; b<NY_GRID; ++b) head[a][b]=-1;
    for (int i=0; i<n; ++i) {
        int a=(int)(cloud->x[i]/GRID_STEP);
        int b=(int)((cloud->y[i]+Y_MAX)/GRID_STEP);
        next_idx[i]=head[a][b]; head[a][b]=i;
    }
    for (int i=0; i<n; ++i) {
        if (cloud->z[i] <= Z_OUTLIER) continue;
        int a=(int)(cloud->x[i]/GRID_STEP);
        int b=(int)((cloud->y[i]+Y_MAX)/GRID_STEP);
        int neighbour=0;
        for (int u=a-1; u<=a+1 && !neighbour; ++u) {
            if (u<0 || u>=NX_GRID) continue;
            for (int v=b-1; v<=b+1 && !neighbour; ++v) {
                if (v<0 || v>=NY_GRID) continue;
                for (int j=head[u][v]; j!=-1; j=next_idx[j]) {
                    if (j==i) continue;
                    double dx=cloud->x[i]-cloud->x[j];
                    double dy=cloud->y[i]-cloud->y[j];
                    double dz=cloud->z[i]-cloud->z[j];
                    if (dx*dx+dy*dy+dz*dz <= GRID_STEP*GRID_STEP) {
                        neighbour=1; break;
                    }
                }
            }
        }
        to_delete[i]=!neighbour;
    }
    int removed=0;
    for (int i=n-1; i>=0; --i)
        if (to_delete[i]) { remove_point(cloud,i); ++removed; }
    free(next_idx); free(to_delete);
    return removed;
}

void preprocess_with_boxes(t_point_cloud *cloud, const t_box boxes[2])
{
    if (!cloud) return;
    int original=cloud->npoints, invalid=0, behind=0, outside=0;
    int body=0, clusters[2]={0,0};
    for (int i=0; i<cloud->npoints;) {
        double x=cloud->x[i], y=cloud->y[i], z=cloud->z[i];
        if (!isfinite(x)||!isfinite(y)||!isfinite(z)) ++invalid;
        else if (boxes && inside_box(&boxes[0],x,y,z)) ++clusters[0];
        else if (boxes && inside_box(&boxes[1],x,y,z)) ++clusters[1];
        else if (x<0) ++behind;
        else if (x>=X_MAX || fabs(y)>Y_MAX) ++outside;
        else if (x<=CAR_LENGTH/2 && fabs(y)<=CAR_WIDTH/2) ++body;
        else { ++i; continue; }
        remove_point(cloud,i);
    }
    int outliers=filter_outliers(cloud);
    printf("\n--- Preprocessing ---\n");
    printf("Original points: %d\nInvalid: %d\nBehind: %d\nOutside region: %d\n",original,invalid,behind,outside);
    printf("Car zone: %d\nCluster 1: %d\nCluster 2: %d\nIsolated elevated outliers: %d\n",body,clusters[0],clusters[1],outliers);
    printf("Points removed: %d\nPoints remaining: %d\n",original-cloud->npoints,cloud->npoints);
}

void preprocess(t_point_cloud *cloud)
{
    const t_box boxes[2] = {
        {-.65, -.15,  .28,  .82, -.24, .25, 1},
        {-.86, -.19, -.78, -.25, -.25, .33, 1}
    };
    preprocess_with_boxes(cloud, boxes);
}


t_class *classify_points(const t_point_cloud *cloud)
{
    if (cloud == NULL || cloud->npoints == 0)
        return NULL;

    double min_z[NUM_X_STRIPS];
    double reference[NUM_X_STRIPS];

    int count[NUM_X_STRIPS] = {0};
    int valid_strips[NUM_X_STRIPS] = {0};

    int first = -1;
    int last_strip = -1;

    for (int j = 0; j < NUM_X_STRIPS; j++) {
        min_z[j] = DBL_MAX;
        reference[j] = 0.0;
    }

    for (int i = 0; i < cloud->npoints; i++) {

        double x = cloud->x[i];
        double y = cloud->y[i];
        double z = cloud->z[i];

        int strip = (int)x;

        if (strip < 0 || strip >= NUM_X_STRIPS)
            continue;

        if (fabs(y) > 1.5)
            continue;

        count[strip]++;

        if (z < min_z[strip])
            min_z[strip] = z;
    }

    for (int j = 0; j < NUM_X_STRIPS; j++) {

        if (count[j] < MIN_POINTS)
            continue;

        double z = min_z[j];

        if (last_strip == -1) {

            if (j > 4 || z < -1.2 || z > -0.55)
                continue;

            first = j;

        } else {

            double distance = j - last_strip;

            double diff =
                fabs(z - reference[last_strip]);

            if (distance > 4 ||
                diff >
                MAX_SLOPE * distance + 0.08)
                continue;
        }

        reference[j] = z;
        valid_strips[j] = 1;
        last_strip = j;
    }

    t_class *classes =
        malloc(cloud->npoints * sizeof(t_class));

    if (classes == NULL)
        return NULL;

    int n_ground = 0;
    int n_obstacles = 0;
    int n_unknown = 0;

    for (int i = 0; i < cloud->npoints; i++) {

        double x = cloud->x[i];
        double z = cloud->z[i];

        if (first == -1 ||
            x < first - 0.5 ||
            x > last_strip + 1.5) {

            classes[i] = UNKNOWN;
            n_unknown++;
            continue;
        }

        int left = -1;
        int right = -1;

        for (int j = first; j <= last_strip; j++) {

            if (!valid_strips[j])
                continue;

            if (j + 0.5 <= x)
                left = j;

            if (j + 0.5 >= x) {
                right = j;
                break;
            }
        }

        double z_ground;

        if (left == -1) {

            z_ground = reference[right];

        } else if (right == -1) {

            z_ground = reference[left];

        } else if (left == right) {

            z_ground = reference[left];

        } else {

            double t =
                (x - (left + 0.5)) /
                (right - left);

            z_ground = reference[left] +
                t * (reference[right] -
                     reference[left]);
        }

        double diff = z - z_ground;

        if (fabs(diff) <= Z_TOLERANCE) {

            classes[i] = GROUND;
            n_ground++;

        } else {

            classes[i] = OBSTACLE;
            n_obstacles++;
        }
    }

    printf("\n--- Classification ---\n");

    printf("Ground points: %d\n", n_ground);

    printf("Obstacle points: %d\n",
           n_obstacles);

    printf("Unknown points: %d\n",
           n_unknown);

    return classes;
}