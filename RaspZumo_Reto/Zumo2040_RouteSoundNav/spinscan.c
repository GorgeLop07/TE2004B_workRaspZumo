#include "spinscan.h"
#include <math.h>

void spinscan_reset(spinscan_t *s) { s->n = 0; }

bool spinscan_add(spinscan_t *s, float theta_rad, const float v[SPIN_SENSORS])
{
    if (s->n >= SPIN_MAX_SAMPLES) return false;
    s->theta[s->n] = theta_rad;
    for (int j = 0; j < SPIN_SENSORS; ++j) s->v[s->n][j] = v[j];
    ++s->n;
    return true;
}

float spinscan_rotation_rad(const spinscan_t *s)
{
    return s->n < 2 ? 0.0f : fabsf(s->theta[s->n - 1] - s->theta[0]);
}

bool spinscan_solve(const spinscan_t *s, float fwd_mm, float spacing_mm, float theta_scale,
                    float offsets[SPIN_SENSORS], float *gx, float *gy, float *snr)
{
    if (s->n < 20 || spinscan_rotation_rad(s) * theta_scale < 300.0f * 0.017453292f) return false;
    int n = s->n;
    float th0 = s->theta[0];

    float mean_j[SPIN_SENSORS] = {0}, all = 0;
    for (int j = 0; j < SPIN_SENSORS; ++j) {
        for (int k = 0; k < n; ++k) mean_j[j] += s->v[k][j];
        mean_j[j] /= n;
        all += mean_j[j];
    }
    all /= SPIN_SENSORS;
    for (int j = 0; j < SPIN_SENSORS; ++j) offsets[j] = mean_j[j] - all;

    /* Least squares of the centred readings on the centred basis for gx, gy. */
    double axx = 0, axy = 0, ayy = 0, bx = 0, by = 0;
    for (int j = 0; j < SPIN_SENSORS; ++j) {
        float lat = (2 - j) * spacing_mm;
        double mbx = 0, mby = 0;
        for (int k = 0; k < n; ++k) {
            float th = th0 + (s->theta[k] - th0) * theta_scale;
            mbx += fwd_mm * cosf(th) - lat * sinf(th);
            mby += fwd_mm * sinf(th) + lat * cosf(th);
        }
        mbx /= n; mby /= n;
        for (int k = 0; k < n; ++k) {
            float th = th0 + (s->theta[k] - th0) * theta_scale;
            double px = fwd_mm * cosf(th) - lat * sinf(th) - mbx;
            double py = fwd_mm * sinf(th) + lat * cosf(th) - mby;
            double r = s->v[k][j] - mean_j[j];
            axx += px * px; axy += px * py; ayy += py * py; bx += px * r; by += py * r;
        }
    }
    double det = axx * ayy - axy * axy;
    if (det < 1e-6) return false;
    *gx = (float)((ayy * bx - axy * by) / det);
    *gy = (float)((axx * by - axy * bx) / det);

    /* Signal-to-noise of the fit. */
    double sig = 0, res = 0;
    int cnt = 0;
    for (int j = 0; j < SPIN_SENSORS; ++j) {
        float lat = (2 - j) * spacing_mm;
        double mbx = 0, mby = 0;
        for (int k = 0; k < n; ++k) {
            float th = th0 + (s->theta[k] - th0) * theta_scale;
            mbx += fwd_mm * cosf(th) - lat * sinf(th);
            mby += fwd_mm * sinf(th) + lat * cosf(th);
        }
        mbx /= n; mby /= n;
        for (int k = 0; k < n; ++k) {
            float th = th0 + (s->theta[k] - th0) * theta_scale;
            double px = fwd_mm * cosf(th) - lat * sinf(th) - mbx;
            double py = fwd_mm * sinf(th) + lat * cosf(th) - mby;
            double fit = *gx * px + *gy * py;
            double r = s->v[k][j] - mean_j[j];
            sig += fit * fit; res += (r - fit) * (r - fit); ++cnt;
        }
    }
    *snr = res > 1e-9 ? (float)sqrt(sig / res) : 99.0f;
    (void)cnt;
    return true;
}
