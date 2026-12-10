#ifndef POINT_CLOUD_H
#define POINT_CLOUD_H

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    double *x;
    double *y;
    double *z;
    int npoints;
} t_point_cloud;

typedef enum {
    GROUND = 0,
    OBSTACLE = 1,
    UNKNOWN = 2
} t_class;

typedef struct {
    double angle;
    double distance;
    double x_final;
    double y_final;
    int valid;
} t_path;

// Module 1: reading + statistics (Task 1)
t_point_cloud *read_file(const char *filename);

void compute_statistics(const t_point_cloud *cloud);

void free_cloud(t_point_cloud *cloud);

typedef struct {
    double xmin, xmax, ymin, ymax, zmin, zmax;
    int active;
} t_box;

// Module 2: pre-processing + classification (Task 2)
void preprocess_with_boxes(t_point_cloud *cloud, const t_box boxes[2]);
void preprocess(t_point_cloud *cloud);

t_class *classify_points(const t_point_cloud *cloud);

// Module 3: drivable area + path selection (Task 3)
t_point_cloud *extract_drivable_area(const t_point_cloud *cloud, const t_class *classes);
t_path choose_path(
    const t_point_cloud *cloud,
    const t_class *classes
);

#ifdef __cplusplus
}
#endif

#endif
