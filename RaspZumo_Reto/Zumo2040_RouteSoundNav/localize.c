#include "localize.h"
#include <math.h>
#include "gray_map_grid.h"

#define TWO_PI 6.283185307f
#define OUTSIDE_E2 9.0f          /* a sensor off the sheet counts like a 3-sigma miss */
#define E2_CAP 9.0f              /* robust: one reading never counts more than 3 sigma (tape, dust) */

static float wrap(float a)
{
    while (a > 3.14159265f) a -= TWO_PI;
    while (a < -3.14159265f) a += TWO_PI;
    return a;
}

/* xorshift32 and a cheap normal (sum of 4 uniforms: no log / sqrt per sample on a core without FPU). */
static uint32_t next(uint32_t *s) { uint32_t x = *s; x ^= x << 13; x ^= x >> 17; x ^= x << 5; return *s = x; }
static float uni(uint32_t *s) { return (float)(next(s) >> 8) * (1.0f / 16777216.0f); }
static float gauss(uint32_t *s) { return (uni(s) + uni(s) + uni(s) + uni(s) - 2.0f) * 1.7320508f; }

float pf_map_us(float x, float y)
{
    float gx = (x - GRID_X0_MM) / GRID_CELL_MM - 0.5f, gy = (y - GRID_Y0_MM) / GRID_CELL_MM - 0.5f;
    if (gx < -0.5f || gy < -0.5f || gx > GRID_NX - 0.5f || gy > GRID_NY - 0.5f) return -1.0f;
    int ix = (int)floorf(gx), iy = (int)floorf(gy);
    float fx = gx - ix, fy = gy - iy;
    int x0 = ix < 0 ? 0 : ix, y0 = iy < 0 ? 0 : iy;
    int x1 = ix + 1 >= GRID_NX ? GRID_NX - 1 : ix + 1, y1 = iy + 1 >= GRID_NY ? GRID_NY - 1 : iy + 1;
    float a = gray_grid[y0][x0] + fx * (gray_grid[y0][x1] - gray_grid[y0][x0]);
    float b = gray_grid[y1][x0] + fx * (gray_grid[y1][x1] - gray_grid[y1][x0]);
    return a + fy * (b - a);
}

void pf_init(pf_t *f, uint32_t seed, float x, float y, float th, float sigma_xy, float sigma_th)
{
    f->rng = seed ? seed : 1u;
    for (int i = 0; i < PF_N; ++i) {
        f->p[i].x = x + sigma_xy * gauss(&f->rng);
        f->p[i].y = y + sigma_xy * gauss(&f->rng);
        f->p[i].th = wrap(th + sigma_th * gauss(&f->rng));
        f->p[i].w = 1.0f / PF_N;
    }
    f->ess = PF_N;
    f->updates = f->resamples = 0;
}

void pf_predict(pf_t *f, const pf_params_t *p, float ds, float dth, bool pivot)
{
    if (ds == 0.0f && dth == 0.0f) return;
    float sd = p->ds_k * fabsf(ds) + p->ds_min_mm;
    float st = (pivot ? p->pivot_th_k : p->drive_th_k) * fabsf(dth) + p->th_per_mm * fabsf(ds);
    for (int i = 0; i < PF_N; ++i) {
        pf_particle_t *q = &f->p[i];
        float d = ds + sd * gauss(&f->rng);
        float t = dth + st * gauss(&f->rng);
        float mid = q->th + 0.5f * t;
        q->x += d * cosf(mid);
        q->y += d * sinf(mid);
        q->th = wrap(q->th + t);
    }
}

/* Systematic resampling + a little jitter so copies of one particle do not stay identical. */
static void resample(pf_t *f, float jitter_mm)
{
    static pf_particle_t old[PF_N];
    for (int i = 0; i < PF_N; ++i) old[i] = f->p[i];
    float step = 1.0f / PF_N, u = uni(&f->rng) * step, c = old[0].w;
    int j = 0;
    for (int i = 0; i < PF_N; ++i) {
        float target = u + i * step;
        while (target > c && j < PF_N - 1) c += old[++j].w;
        f->p[i] = old[j];
        f->p[i].x += jitter_mm * gauss(&f->rng);
        f->p[i].y += jitter_mm * gauss(&f->rng);
        f->p[i].th = wrap(f->p[i].th + 0.01f * gauss(&f->rng));
        f->p[i].w = step;
    }
    ++f->resamples;
}

void pf_update(pf_t *f, const pf_params_t *p, const uint32_t us[5])
{
    static float logw[PF_N];
    float best = -1e30f;
    for (int i = 0; i < PF_N; ++i) {
        const pf_particle_t *q = &f->p[i];
        float c = cosf(q->th), s = sinf(q->th), e2 = 0.0f;
        for (int j = 0; j < 5; ++j) {
            if (us[j] >= 5000u) continue;                       /* timeout: no information */
            float lat = p->lat_mm[j];
            float m = pf_map_us(q->x + p->fwd_mm * c - lat * s, q->y + p->fwd_mm * s + lat * c);
            if (m < 0.0f) { e2 += OUTSIDE_E2; continue; }
            float expect = m + p->off_us[j];
            float e = ((float)us[j] - expect) / (p->meas_min_us + p->meas_k * expect);
            e *= e;
            e2 += e < E2_CAP ? e : E2_CAP;
        }
        logw[i] = -0.5f * p->temper * e2 + logf(q->w > 1e-30f ? q->w : 1e-30f);
        if (logw[i] > best) best = logw[i];
    }
    float sum = 0.0f;
    for (int i = 0; i < PF_N; ++i) { f->p[i].w = expf(logw[i] - best); sum += f->p[i].w; }
    float sq = 0.0f;
    for (int i = 0; i < PF_N; ++i) { f->p[i].w /= sum; sq += f->p[i].w * f->p[i].w; }
    f->ess = 1.0f / sq;
    ++f->updates;
    if (f->ess < 0.5f * PF_N) resample(f, p->jitter_mm > 0.0f ? p->jitter_mm : 2.0f);
}

void pf_estimate(const pf_t *f, float *x, float *y, float *th, float *spread_mm)
{
    float mx = 0, my = 0, cs = 0, sn = 0;
    for (int i = 0; i < PF_N; ++i) {
        const pf_particle_t *q = &f->p[i];
        mx += q->w * q->x; my += q->w * q->y;
        cs += q->w * cosf(q->th); sn += q->w * sinf(q->th);
    }
    float v = 0;
    for (int i = 0; i < PF_N; ++i) {
        float dx = f->p[i].x - mx, dy = f->p[i].y - my;
        v += f->p[i].w * (dx * dx + dy * dy);
    }
    *x = mx; *y = my; *th = atan2f(sn, cs);
    *spread_mm = sqrtf(v);
}
