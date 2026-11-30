#include "soundnav.h"
#include <math.h>

#define DEG2RAD 0.017453292519943295f
#define RAD2DEG 57.29577951308232f

static float wrap_deg(float a)
{
    while (a > 180.0f) a -= 360.0f;
    while (a < -180.0f) a += 360.0f;
    return a;
}

static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

void soundnav_reset(soundnav_state_t *s)
{
    s->dir_x = s->dir_y = 0.0f;
    s->have_dir = false;
    s->pivoting = false;
    s->have_grad = false;
    s->last_gx = s->last_gy = 0.0f;
}

void soundnav_step(const soundnav_params_t *p, soundnav_state_t *s, float time_s,
                   float x, float y, float heading_deg,
                   bool grad_ok, float gx, float gy, int direction,
                   soundnav_out_t *out)
{
    float hx = cosf(heading_deg * DEG2RAD), hy = sinf(heading_deg * DEG2RAD);
    if (!s->have_dir) { s->dir_x = hx; s->dir_y = hy; s->have_dir = true; }

    float mag = hypotf(gx, gy);
    out->using_gradient = grad_ok && mag >= p->grad_min;
    if (out->using_gradient) {            /* remember it: a parked robot sees no slope */
        s->last_gx = gx; s->last_gy = gy; s->have_grad = true;
    }
    if (s->have_grad) {                   /* current or last good gradient, with the commanded sign */
        float lm = hypotf(s->last_gx, s->last_gy);
        float nx = direction * s->last_gx / lm, ny = direction * s->last_gy / lm;
        float k = out->using_gradient ? p->smooth : 1.0f;  /* a flipped command applies at once */
        s->dir_x = (1.0f - k) * s->dir_x + k * nx;
        s->dir_y = (1.0f - k) * s->dir_y + k * ny;
        float n = hypotf(s->dir_x, s->dir_y);
        if (n < 1e-3f) { s->dir_x = nx; s->dir_y = ny; }
        else { s->dir_x /= n; s->dir_y /= n; }
    }

    /* Soft field edge: outward normal of the sides that have been crossed. */
    float lim = p->half_size - p->margin;
    float ox = 0, oy = 0;
    if (x - p->center_x > lim) ox = 1; else if (x - p->center_x < -lim) ox = -1;
    if (y - p->center_y > lim) oy = 1; else if (y - p->center_y < -lim) oy = -1;
    bool outside = (ox != 0.0f || oy != 0.0f);

    /* At the edge, drop only the outward part of the wanted direction and slide along it. */
    float wx = s->dir_x, wy = s->dir_y;
    if (ox != 0.0f && wx * ox > 0.0f) wx = 0.0f;
    if (oy != 0.0f && wy * oy > 0.0f) wy = 0.0f;
    if (outside && hypotf(wx, wy) < 0.2f) {  /* nothing left to follow along the edge */
        out->left = out->right = 0;
        out->pivoting = false;
        out->at_edge = true;
        out->desired_deg = atan2f(s->dir_y, s->dir_x) * RAD2DEG;
        out->error_deg = wrap_deg(out->desired_deg - heading_deg);
        return;
    }
    if (outside) { float n = hypotf(wx, wy); wx /= n; wy /= n; }

    float desired = atan2f(wy, wx) * RAD2DEG;
    float error = wrap_deg(desired - heading_deg);
    out->desired_deg = desired;
    out->error_deg = error;
    out->at_edge = outside;

    if (fabsf(error) > p->pivot_enter_deg) s->pivoting = true;
    else if (fabsf(error) <= p->pivot_exit_deg) s->pivoting = false;

    /* Do not keep driving outward at the edge: turn back along it first. */
    bool heading_outward = outside && (hx * ox + hy * oy > 0.3f);
    bool pivot = s->pivoting || heading_outward;

    out->pivoting = pivot;
    if (pivot) {
        float sgn = error >= 0.0f ? 1.0f : -1.0f;
        out->left = (int)lroundf(-sgn * p->pivot_speed);
        out->right = (int)lroundf(sgn * p->pivot_speed);
        return;
    }

    float weave = p->weave_pwm * sinf(6.283185307f * time_s / p->weave_period_s);
    float turn = clampf(p->kp * error * 10.0f, -p->max_turn, p->max_turn) + weave;
    out->left = (int)lroundf(p->speed - turn);
    out->right = (int)lroundf(p->speed + turn);
}
