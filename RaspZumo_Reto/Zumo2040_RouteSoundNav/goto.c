#include "goto.h"
#include <math.h>

#define RAD2DEG 57.29577951308232f
#define OVERSHOOT_MM 25.0f   /* moving away from the closest approach by this much counts as arrived */

static float wrap_rad(float a)
{
    while (a > 3.14159265f) a -= 6.28318531f;
    while (a < -3.14159265f) a += 6.28318531f;
    return a;
}

void goto_start(goto_state_t *s, float tx, float ty)
{
    s->tx = tx;
    s->ty = ty;
    s->active = true;
    s->aligning = true;      /* decided on the first step from the real heading error */
    s->best_mm = 1e9f;
    s->line = false;
}

void goto_start_line(goto_state_t *s, float ax, float ay, float tx, float ty)
{
    goto_start(s, tx, ty);
    s->line = true;
    s->ax = ax;
    s->ay = ay;
}

void goto_step(const goto_params_t *p, goto_state_t *s, float x, float y, float theta, goto_out_t *out)
{
    float dx = s->tx - x, dy = s->ty - y;
    float d = hypotf(dx, dy);
    float aim_x = s->tx, aim_y = s->ty;
    bool line_done = false;
    if (s->line) {
        /* Progress t along the segment and a pursuit point `look` further on it. */
        float ux = s->tx - s->ax, uy = s->ty - s->ay, len = hypotf(ux, uy);
        if (len > 1.0f) {
            ux /= len; uy /= len;
            float t = (x - s->ax) * ux + (y - s->ay) * uy;
            float look = p->line_look_mm > 0.0f ? p->line_look_mm : 100.0f;
            float ta = t + look < len ? t + look : len;
            if (ta < 0.0f) ta = 0.0f;
            aim_x = s->ax + ta * ux;
            aim_y = s->ay + ta * uy;
            line_done = t >= len - p->capture_mm;
        }
    }
    float ex = aim_x - x, ey = aim_y - y;
    float da = hypotf(ex, ey);
    float err = wrap_rad(atan2f(ey, ex) - theta);
    out->dist_mm = d;
    out->err_deg = err * RAD2DEG;
    out->left = out->right = 0;
    out->pivot = false;
    out->arrived = false;
    if (!s->active) return;

    /* Arrived: inside the capture radius, past the end of the line, or it passed its closest approach
     * near the target (the camera correction can jump the estimate past it; turning back for a few mm is
     * not worth it). */
    if (d < s->best_mm) s->best_mm = d;
    if (d < p->capture_mm || line_done ||
        (!s->line && s->best_mm < 4.0f * p->capture_mm && d > s->best_mm + OVERSHOOT_MM)) {
        s->active = false;
        out->arrived = true;
        return;
    }

    float abs_deg = fabsf(out->err_deg);
    if (abs_deg > p->align_enter_deg) s->aligning = true;
    else if (abs_deg <= p->align_exit_deg) s->aligning = false;
    if (s->aligning) {
        int sgn = err >= 0.0f ? 1 : -1;      /* + = target to the left: turn CCW */
        out->left = (int)lroundf(-sgn * p->pivot_speed);
        out->right = (int)lroundf(sgn * p->pivot_speed);
        out->pivot = true;
        return;
    }

    /* Speed: full far away, down to min_speed at the target, and lower while the heading error is large. */
    float f = d / p->slow_mm;
    if (f > 1.0f) f = 1.0f;
    float v = p->min_speed + (p->cruise - p->min_speed) * f;
    float c = cosf(err);
    if (c < 0.5f) c = 0.5f;
    v *= c;
    if (v < p->min_speed) v = p->min_speed;

    /* Pure pursuit: the target itself (point mode) or the point ahead on the segment (line mode). */
    float k = 2.0f * sinf(err) / (da > p->look_min_mm ? da : p->look_min_mm);
    if (k > p->max_curvature) k = p->max_curvature;
    if (k < -p->max_curvature) k = -p->max_curvature;
    float half = 0.5f * p->track_mm * (k > 0.0f ? p->turn_gain_left : p->turn_gain_right);
    out->left = (int)lroundf(v * (1.0f - k * half));
    out->right = (int)lroundf(v * (1.0f + k * half));
}
