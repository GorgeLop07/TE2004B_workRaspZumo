#include "pose_est.h"
#include <math.h>

#define PE_PI 3.14159265358979f

static float wrap(float a)
{
    while (a > PE_PI) a -= 2.0f * PE_PI;
    while (a < -PE_PI) a += 2.0f * PE_PI;
    return a;
}

static void push(pose_est_t *e, uint32_t t_ms)
{
    e->head = (e->head + 1) % POSE_EST_HISTORY;
    e->hist[e->head] = e->odo;
    e->hist_t[e->head] = t_ms;
    if (e->count < POSE_EST_HISTORY) ++e->count;
}

void pose_est_reset(pose_est_t *e, uint32_t t_ms, float x_mm, float y_mm, float theta_rad)
{
    odom_set(&e->odo, x_mm, y_mm, theta_rad);
    e->tx = e->ty = e->tth = 0.0f;
    e->head = -1;
    e->count = 0;
    push(e, t_ms);
    e->valid = true;
    e->last_err_mm = e->last_err_rad = 0.0f;
}

void pose_est_odometry(pose_est_t *e, const pose_est_params_t *p, uint32_t t_ms, int32_t dl, int32_t dr)
{
    if (!e->valid) return;
    odom_update(&e->odo, dl, dr, p->mm_per_tick, p->track_drive_mm, p->track_pivot_mm);
    push(e, t_ms);
}

/* Odometry pose at time t: linear interpolation in the history (oldest / newest outside it). */
static odom_t odo_at(const pose_est_t *e, uint32_t t)
{
    int i = e->head;
    for (int k = 0; k < e->count - 1; ++k) {
        int prev = (i + POSE_EST_HISTORY - 1) % POSE_EST_HISTORY;
        if ((int32_t)(t - e->hist_t[prev]) >= 0) {
            const odom_t *a = &e->hist[prev], *b = &e->hist[i];
            uint32_t span = e->hist_t[i] - e->hist_t[prev];
            float f = span ? (float)(t - e->hist_t[prev]) / (float)span : 1.0f;
            if (f > 1.0f) f = 1.0f;
            odom_t o = { a->x_mm + f * (b->x_mm - a->x_mm), a->y_mm + f * (b->y_mm - a->y_mm),
                         a->theta_rad + f * (b->theta_rad - a->theta_rad) };
            return o;
        }
        i = prev;
    }
    return e->hist[i];
}

static void apply_t(const pose_est_t *e, const odom_t *o, float *x, float *y, float *th)
{
    float c = cosf(e->tth), s = sinf(e->tth);
    *x = e->tx + c * o->x_mm - s * o->y_mm;
    *y = e->ty + s * o->x_mm + c * o->y_mm;
    *th = o->theta_rad + e->tth;
}

void pose_est_camera(pose_est_t *e, const pose_est_params_t *p, uint32_t t_meas_ms,
                     float x_mm, float y_mm, float theta_rad)
{
    if (!e->valid) { pose_est_reset(e, t_meas_ms, x_mm, y_mm, theta_rad); return; }
    odom_t o = odo_at(e, t_meas_ms);
    float ex, ey, eth;                                    /* estimate when the camera saw the robot */
    apply_t(e, &o, &ex, &ey, &eth);
    float dx = x_mm - ex, dy = y_mm - ey, dth = wrap(theta_rad - eth);
    e->last_err_mm = hypotf(dx, dy);
    e->last_err_rad = dth;
    float gxy = p->gain_xy, gth = p->gain_th;
    if (e->last_err_mm > p->jump_mm) gxy = gth = 1.0f;   /* lost track (e.g. lifted): trust the camera */
    float tgt_x = ex + gxy * dx, tgt_y = ey + gxy * dy, tgt_th = eth + gth * dth;
    /* New T so that T (+) o = target: rotation first, then the offset. */
    e->tth = wrap(tgt_th - o.theta_rad);
    float c = cosf(e->tth), s = sinf(e->tth);
    e->tx = tgt_x - (c * o.x_mm - s * o.y_mm);
    e->ty = tgt_y - (s * o.x_mm + c * o.y_mm);
}

void pose_est_get(const pose_est_t *e, float *x_mm, float *y_mm, float *theta_rad)
{
    apply_t(e, &e->odo, x_mm, y_mm, theta_rad);
    *theta_rad = wrap(*theta_rad);
}
