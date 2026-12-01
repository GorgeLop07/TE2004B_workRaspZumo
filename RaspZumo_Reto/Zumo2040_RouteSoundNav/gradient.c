#include "gradient.h"
#include <math.h>

void grad_reset(grad_window_t *w, int capacity)
{
    w->count = 0;
    w->head = 0;
    w->capacity = capacity > GRAD_MAX_WINDOW ? GRAD_MAX_WINDOW : (capacity < 4 ? 4 : capacity);
}

void grad_add(grad_window_t *w, float x, float y, float value)
{
    w->x[w->head] = x;
    w->y[w->head] = y;
    w->v[w->head] = value;
    w->head = (w->head + 1) % w->capacity;
    if (w->count < w->capacity) ++w->count;
}

bool grad_fit(const grad_window_t *w, float ridge, float *gx, float *gy, float *spread_mm)
{
    if (w->count < 4) return false;
    int n = w->count;
    float mx = 0, my = 0, mv = 0;
    for (int i = 0; i < n; ++i) { mx += w->x[i]; my += w->y[i]; mv += w->v[i]; }
    mx /= n; my /= n; mv /= n;

    float sxx = 0, sxy = 0, syy = 0, sxv = 0, syv = 0;
    for (int i = 0; i < n; ++i) {
        float dx = w->x[i] - mx, dy = w->y[i] - my, dv = w->v[i] - mv;
        sxx += dx * dx; sxy += dx * dy; syy += dy * dy;
        sxv += dx * dv; syv += dy * dv;
    }
    float a = sxx + ridge, d = syy + ridge, det = a * d - sxy * sxy;
    if (det < 1e-6f) return false;
    *gx = (d * sxv - sxy * syv) / det;
    *gy = (a * syv - sxy * sxv) / det;

    /* Smallest eigenvalue of the covariance -> thinnest spread. */
    float tr = (sxx + syy) / n, dt = (sxx * syy - sxy * sxy) / ((float)n * n);
    float disc = tr * tr / 4.0f - dt;
    float lmin = tr / 2.0f - sqrtf(disc > 0 ? disc : 0);
    *spread_mm = sqrtf(lmin > 0 ? lmin : 0);
    return true;
}
