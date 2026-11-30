#ifndef ODOMETRY_H
#define ODOMETRY_H

#include <stdint.h>

/*
 * Dead reckoning from the wheel encoders (differential drive). Forward wheel
 * motion is positive. theta is in radians, 0 = +X, counter-clockwise positive,
 * and it is NOT wrapped (a full turn adds 2*pi), so callers can measure rotation.
 * The camera, when visible, can overwrite the pose with odom_set().
 */
typedef struct { float x_mm, y_mm, theta_rad; } odom_t;

void odom_set(odom_t *o, float x_mm, float y_mm, float theta_rad);
/* The wheels slip much more when turning in place than when driving, so the heading uses
 * track_pivot_mm when the wheels move in opposite directions and track_drive_mm otherwise. */
void odom_update(odom_t *o, int32_t left_ticks, int32_t right_ticks,
                 float mm_per_tick, float track_drive_mm, float track_pivot_mm);

#endif
