#ifndef LOCALIZE_H
#define LOCALIZE_H
/*
 * Localization WITHOUT the camera: wheel encoders + the gray map of the sheet (gray_map_grid.h,
 * measured beforehand with the survey). A particle filter: each particle is a guess (x, y, heading).
 *   predict: every particle moves with the odometry plus random noise (slip, track width, scale), so
 *            the cloud spreads out where the encoders alone are not trusted;
 *   update:  every particle predicts what each of the five sensors should read at its floor spot
 *            (map + sensor offset); particles whose prediction matches the real reading gain weight;
 *   resample when few particles carry the weight, so the cloud follows the likely ones.
 * Where the sheet is uniform (the light plateau) all particles predict the same and the update does
 * nothing: the pose comes from the encoders. Where the gray changes it pulls the cloud onto the map.
 * Pure C (no Pico dependencies): tested on the PC with the real map (tests/unit_zumo.c UT-11).
 */
#include <stdbool.h>
#include <stdint.h>

#define PF_N 150

typedef struct { float x, y, th, w; } pf_particle_t;

typedef struct {
    pf_particle_t p[PF_N];
    uint32_t rng;
    float ess;                   /* effective sample size after the last update (PF_N = all equal) */
    uint32_t updates, resamples;
} pf_t;

typedef struct {
    float fwd_mm;                /* sensor row ahead of the robot centre                  */
    const float *lat_mm;         /* lateral position of S1..S5, left positive             */
    const float *off_us;         /* reading of each sensor minus the row mean (bias)      */
    float ds_k, ds_min_mm;       /* distance noise: k * |ds| + min                        */
    float drive_th_k;            /* heading noise while driving: k * |dth| ...            */
    float th_per_mm;             /* ... + this many rad per mm driven                     */
    float pivot_th_k;            /* heading noise turning in place (track width uncertain) */
    float meas_min_us, meas_k;   /* reading noise: min + k * expected                     */
    float temper;                /* < 1: readings are correlated, trust each one less      */
    float jitter_mm;             /* position jitter after resampling                      */
} pf_params_t;

void pf_init(pf_t *f, uint32_t seed, float x, float y, float th, float sigma_xy, float sigma_th);
/* ds: distance driven (mm), dth: heading change (rad) since the last call; pivot: turning in place. */
void pf_predict(pf_t *f, const pf_params_t *p, float ds, float dth, bool pivot);
/* us: the five discharge times. Readings at the timeout are ignored. */
void pf_update(pf_t *f, const pf_params_t *p, const uint32_t us[5]);
/* Weighted mean pose and its spread (rms distance of the particles from it, mm). */
void pf_estimate(const pf_t *f, float *x, float *y, float *th, float *spread_mm);
/* Map value (us) at a floor point, bilinear; negative outside the sheet. */
float pf_map_us(float x, float y);

#endif
