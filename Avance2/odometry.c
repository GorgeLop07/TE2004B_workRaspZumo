#include "odometry.h"
#include <math.h>
#include <stdbool.h>

void odom_set(odom_t *o, float x_mm, float y_mm, float theta_rad)
{
    o->x_mm = x_mm; o->y_mm = y_mm; o->theta_rad = theta_rad;
}

void odom_update(odom_t *o, int32_t left_ticks, int32_t right_ticks,
                 float mm_per_tick, float track_drive_mm, float track_pivot_mm)
{
    float dl = left_ticks * mm_per_tick, dr = right_ticks * mm_per_tick;
    float ds = 0.5f * (dl + dr);
    bool pivoting = (dl < 0.0f) != (dr < 0.0f) && dl != 0.0f && dr != 0.0f;
    float dth = (dr - dl) / (pivoting ? track_pivot_mm : track_drive_mm);           /* right faster = turning left (CCW) */
    float mid = o->theta_rad + 0.5f * dth;      /* midpoint heading */
    o->x_mm += ds * cosf(mid);
    o->y_mm += ds * sinf(mid);
    o->theta_rad += dth;
}
