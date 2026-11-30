#ifndef PATH_H
#define PATH_H

#include <stdbool.h>
#include <stdint.h>

/*
 * Smooth reference path built from the waypoints.
 *
 * Every pair of consecutive waypoints is joined by a cubic Bezier curve. The
 * tangent at each waypoint is the direction between its neighbours, so the
 * curves meet with a continuous heading (C1): the robot never has to stop or
 * pivot at a waypoint. The Beziers are sampled once at start-up into a dense
 * polyline with arclength, curvature and a speed profile for each point.
 * This file has no Pico dependencies so it can be tested on the PC.
 */

#define PATH_MAX_POINTS 700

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
    float tangent_scale;    /* Bezier handle length / chord (1/3 = Catmull) */
    float cruise_speed;     /* PWM on straights                             */
    float min_speed;        /* PWM floor in tight curves                    */
    float slow_radius_mm;   /* below this radius the speed is reduced       */
    float decel_per_mm;     /* PWM that may be lost per mm before a curve   */
    float accel_per_mm;     /* PWM that may be gained per mm after a curve  */
    float end_speed;        /* PWM at the last point                        */
} path_params_t;

/* Builds the path through pts[0..n-1] (in order). If closed is true the last
 * point links back to the first for tangent computation; the path itself
 * still ends at the last point passed in (pass the start point again at the
 * end to make a full lap). Returns false if it does not fit in PATH_MAX_POINTS. */
bool path_build(path_t *path, const float (*xy)[2], int n, bool closed,
                const path_params_t *params);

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
