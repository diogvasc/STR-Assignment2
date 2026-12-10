#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "point_cloud.h"

static void test_filters(void)
{
    double x[] = {-.35, -.41, -2.5, 15, 3, 5, 5.1};
    double y[] = { .50, -.48,   0,  8, 0, 2, 2};
    double z[] = {   0,    0,   0,  4,-.83,2,2.1};
    t_point_cloud c = {x,y,z,7};
    preprocess(&c);
    assert(c.npoints == 3);
    int low=0, high=0;
    for (int i=0;i<c.npoints;++i) {
        assert(c.x[i] >= 0 && c.x[i] < 15);
        if (c.z[i] < 0) ++low;
        else ++high;
    }
    assert(low==1 && high==2);
}

static void test_classification(void)
{
    double x[17], y[17], z[17];
    int n=0;
    for (int j=2;j<=4;++j) {
        for (int k=0;k<5;++k) {
            x[n]=j+0.5;
            y[n]=-.8+.4*k;
            z[n]=-.85+.10*(j-2);
            ++n;
        }
    }
    x[n]=3.5; y[n]=0; z[n]=.3; ++n;
    x[n]=12; y[n]=0; z[n]=.3; ++n;
    t_point_cloud c={x,y,z,n};
    t_class *classes=classify_points(&c);
    assert(classes);
    for (int j=0;j<15;++j) assert(classes[j]==GROUND);
    assert(classes[15]==OBSTACLE && classes[16]==UNKNOWN);
    free(classes);
}

static void test_area(void)
{
    double x[] = {3,5,6,3,2,4};
    double y[] = {0.05,0.05,0.05,1.05,1.05,-1.05};
    double z[] = {-.83,0,-.83,-.83,0,-.83};
    t_class classes[] = {GROUND, OBSTACLE, GROUND, GROUND, UNKNOWN, GROUND};
    t_point_cloud c = {x,y,z,6};
    t_point_cloud *a = extract_drivable_area(&c,classes);
    assert(a && a->npoints==2);
    assert(fabs(a->x[0]-3)<1e-9 && fabs(a->x[1]-4)<1e-9);
    free_cloud(a);
}

static void test_path(void)
{
    double x[120], y[120], z[120];
    t_class classes[120];
    int n=0;
    for (int j=0;j<12;++j) {
        for (int k=0;k<6;++k) {
            x[n]=2.25+.5*j;
            y[n]=-.95+.38*k;
            z[n]=-.83;
            classes[n++]=GROUND;
        }
    }
    t_point_cloud c={x,y,z,n};
    t_path path=choose_path(&c,classes);
    assert(path.valid && fabs(path.angle)<1e-9);
    assert(path.distance >= 5 && path.distance <= 6);
    for (int j=0;j<=40;++j) {
        x[n]=5; y[n]=-5+.25*j; z[n]=0; classes[n++]=OBSTACLE;
    }
    c.npoints=n;
    path=choose_path(&c,classes);
    assert(!path.valid || path.distance <= 4);
    c.npoints=1;
    path=choose_path(&c,classes);
    assert(!path.valid);
}

int main(void)
{
    test_filters();
    test_classification();
    test_area();
    test_path();
    puts("All synthetic tests passed.");
    return 0;
}
