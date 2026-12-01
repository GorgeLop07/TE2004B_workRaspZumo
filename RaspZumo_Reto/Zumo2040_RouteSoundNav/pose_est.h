#ifndef POSE_EST_H
#define POSE_EST_H
/*
 * Pose estimate for the lap, updated every control loop (10 ms) instead of every camera sample.
 *
 * The camera pose reaches the Zumo only every ~200 ms and is ~250 ms old when it arrives (camera
 * processing + Wi-Fi broadcast buffering), i.e. ~110 mm behind the robot at full speed. Between
 * samples the pose is propagated with the wheel encoders (odometry). When a camera sample arrives,
 * it is compared with the estimate AT THE TIME THE CAMERA SAW THE ROBOT (kept in a short history),
 * and the correction is carried forward to now.
 *
 * Internally: estimate = T (+) odo, where odo is plain dead reckoning that is never corrected and
 * T a rigid 2-D transform (rotation + offset). A camera correction only changes T, so the odometry
 * motion since the camera instant is kept as measured. No Pico dependencies (PC-testable).
 */
#include <stdbool.h>
#include <stdint.h>
#include "odometry.h"

#define POSE_EST_HISTORY 80   /* odometry samples kept: 800 ms at the 10 ms loop */

typedef struct {
    odom_t odo;                          /* raw dead reckoning                      */
    float tx, ty, tth;                   /* estimate = rotate(odo, tth) + (tx, ty)  */
    uint32_t hist_t[POSE_EST_HISTORY];
    odom_t hist[POSE_EST_HISTORY];
    int head, count;
    bool valid;
    float last_err_mm, last_err_rad;     /* camera - estimate at the camera instant (for the log) */
} pose_est_t;

typedef struct {
    float mm_per_tick, track_drive_mm, track_pivot_mm;
    float gain_xy, gain_th;              /* fraction of the camera error applied per sample */
    float jump_mm;                       /* larger error: take the camera pose as is     */
} pose_est_params_t;

/* Starts the estimate at a camera pose (theta in radians). */
void pose_est_reset(pose_est_t *e, uint32_t t_ms, float x_mm, float y_mm, float theta_rad);
/* Encoder ticks counted since the previous call. */
void pose_est_odometry(pose_est_t *e, const pose_est_params_t *p, uint32_t t_ms, int32_t dl, int32_t dr);
/* A camera pose measured at time t_meas_ms (arrival time minus its age). */
void pose_est_camera(pose_est_t *e, const pose_est_params_t *p, uint32_t t_meas_ms,
                     float x_mm, float y_mm, float theta_rad);
/* Current estimate; theta wrapped to [-pi, pi]. */
void pose_est_get(const pose_est_t *e, float *x_mm, float *y_mm, float *theta_rad);

#endif
