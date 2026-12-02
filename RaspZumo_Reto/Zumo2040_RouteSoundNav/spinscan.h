#ifndef SPINSCAN_H
#define SPINSCAN_H

#include <stdbool.h>

/*
 * Calibration by turning once in place (360 deg) on the gray field.
 *
 * The five sensors read slightly differently on the same surface (offset c_j).
 * While the robot spins, each sensor's reading is  v = m + c_j + g . p_j(theta),
 * where p_j is the position of the sensor relative to the spin centre and g the
 * field gradient. Over a full turn the gradient term averages to zero, so the
 * mean of each sensor gives its offset, and what is left is a sinusoid in the
 * heading whose phase and size give g (direction toward the darker side).
 * It needs only the encoders' heading and the sensors: no camera.
 * Pure C: tested on the PC.
 */

#define SPIN_MAX_SAMPLES 240
#define SPIN_SENSORS     5

typedef struct {
    int n;
    float theta[SPIN_MAX_SAMPLES];             /* rad, unwrapped, from odometry */
    float v[SPIN_MAX_SAMPLES][SPIN_SENSORS];   /* readings, any consistent unit */
} spinscan_t;

void spinscan_reset(spinscan_t *s);
bool spinscan_add(spinscan_t *s, float theta_rad, const float v[SPIN_SENSORS]); /* false when full */
float spinscan_rotation_rad(const spinscan_t *s);   /* total heading change so far */

/* Sensor j is fwd_mm ahead of the spin centre and lat_mm[j] to the left
 * (S1 leftmost). theta_scale multiplies the heading change (used to correct the
 * odometry with the camera). Outputs: offsets[5] (zero mean), gradient gx, gy in
 * reading units per mm (camera/odometry frame), and snr = fitted signal rms over
 * residual rms. Returns false if there is too little rotation (< 300 deg). */
bool spinscan_solve(const spinscan_t *s, float fwd_mm, const float lat_mm[SPIN_SENSORS], float theta_scale,
                    float offsets[SPIN_SENSORS], float *gx, float *gy, float *snr);

#endif
