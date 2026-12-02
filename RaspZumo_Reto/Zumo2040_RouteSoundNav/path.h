#ifndef PATH_H
#define PATH_H

#include <stdbool.h>
#include <stdint.h>

/*
 * Reference path built from the waypoints. Straight runs are exact lines (shortest
 * path, full speed); runs are joined by semicircular U-turns or circular corner
 * arcs that follow the black line. Sampled every ~15 mm with arclength, curvature
 * and a speed profile (v ~ sqrt(R) in curves). No Pico dependencies (PC-testable).
 */
#define PATH_SEG_STRAIGHT 0  /* segment between two waypoints that lie on a straight run   */
#define PATH_SEG_UTURN    1  /* connector: semicircle between two parallel runs            */
#define PATH_SEG_CORNER   2  /* connector: circular arc between two perpendicular runs     */

#define PATH_MAX_POINTS 700
#define PATH_MAX_WAYPOINTS 40

typedef struct {
    float x, y;      /* mm                                   */
    float s;         /* arclength from the first point [mm]  */
    float curvature; /* 1/mm, positive = turning left (CCW)  */
    float speed;     /* PWM units, already smoothed for braking */
} path_point_t;

typedef struct {
    path_point_t pts[PATH_MAX_POINTS];
    int count;
    float length;
} path_t;

typedef struct {
    float spacing_mm;       /* distance between samples (~15)               */
    float corner_radius_mm; /* radius of the CORNER arcs (the U-turn radius comes from the track) */
    float cruise_speed;     /* PWM on straights                             */
    float min_speed;        /* PWM floor in tight curves                    */
    float slow_radius_mm;   /* below this radius the speed is reduced       */
    float decel_per_mm;     /* PWM that may be lost per mm before a curve   */
    float accel_per_mm;     /* PWM that may be gained per mm after a curve  */
    float end_speed;        /* PWM at the last point                        */
} path_params_t;

/* Builds the path through xy[0..n-1]. seg[0..n-2] gives the type of each segment
 * (PATH_SEG_*; NULL = plain polyline). A connector must sit between two runs; if the
 * route ends with a connector, closed = true makes it join the first run again.
 * Returns false if it does not fit in PATH_MAX_POINTS or the geometry is invalid. */
bool path_build(path_t *path, const float (*xy)[2], int n, bool closed,
                const uint8_t *seg, const path_params_t *params);

/* Builds the path from dense surveyed points (already smooth and ~spacing_mm apart, at most
 * PATH_MAX_POINTS): arclength, curvature from the points, same speed profile. */
bool path_build_dense(path_t *path, const int16_t (*xy)[2], int n, const path_params_t *params);

/* Index of the closest path point searching forward from `from`
 * (at most `window` points), so progress never jumps backwards or to a
 * distant part of the loop that passes near the robot. */
int path_closest(const path_t *path, float x, float y, int from, int window);

/* First index at or after `from` that is at least `dist` mm further along
 * the path than `from` (clamped to the last point). */
int path_lookahead_index(const path_t *path, int from, float dist);

/* Smallest speed on the path between from and from + dist (curve anticipation). */
float path_min_speed_ahead(const path_t *path, int from, float dist);

#endif
