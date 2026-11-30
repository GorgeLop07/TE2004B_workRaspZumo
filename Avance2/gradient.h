#ifndef GRADIENT_H
#define GRADIENT_H

#include <stdbool.h>

/*
 * Estimates the direction in which the gray level increases, from samples
 * (x, y, value) taken while the robot moves (x, y in camera mm).
 * A plane value = a + gx*x + gy*y is fitted by ridge-regularised least squares
 * over a sliding window. Where the samples do not constrain the plane (a
 * straight drive only tells the slope ALONG the path) the unobserved
 * component is pulled toward zero, so the estimate never points in a direction
 * the data cannot support.
 * Pure C: no Pico dependencies, tested on the PC.
 */

#define GRAD_MAX_WINDOW 128

typedef struct {
    float x[GRAD_MAX_WINDOW], y[GRAD_MAX_WINDOW], v[GRAD_MAX_WINDOW];
    int count;     /* samples held (<= capacity) */
    int head;      /* next slot to overwrite     */
    int capacity;  /* window length              */
} grad_window_t;

void grad_reset(grad_window_t *w, int capacity);
void grad_add(grad_window_t *w, float x, float y, float value);

/* Returns false if there are fewer than 4 samples. Otherwise gx, gy are in
 * value units per mm, spread_mm is the extent of the samples across their
 * thinnest direction (how well the plane is constrained sideways). */
bool grad_fit(const grad_window_t *w, float ridge, float *gx, float *gy, float *spread_mm);

#endif
