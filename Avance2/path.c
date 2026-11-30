#include "path.h"
#include <math.h>

typedef struct { float x, y; } v2;

static v2 v2_make(float x, float y) { v2 v = { x, y }; return v; }
static v2 v2_add(v2 a, v2 b) { return v2_make(a.x + b.x, a.y + b.y); }
static v2 v2_sub(v2 a, v2 b) { return v2_make(a.x - b.x, a.y - b.y); }
static v2 v2_mul(v2 a, float k) { return v2_make(a.x * k, a.y * k); }
static float v2_len(v2 a) { return sqrtf(a.x * a.x + a.y * a.y); }

static v2 v2_unit(v2 a)
{
    float l = v2_len(a);
    return l > 1e-6f ? v2_mul(a, 1.0f / l) : v2_make(0, 0);
}

static v2 bezier(v2 p0, v2 p1, v2 p2, v2 p3, float t)
{
    float u = 1.0f - t;
    float a = u * u * u, b = 3 * u * u * t, c = 3 * u * t * t, d = t * t * t;
    return v2_make(a * p0.x + b * p1.x + c * p2.x + d * p3.x,
                   a * p0.y + b * p1.y + c * p2.y + d * p3.y);
}

static v2 bezier_d1(v2 p0, v2 p1, v2 p2, v2 p3, float t)
{
    float u = 1.0f - t;
    float a = 3 * u * u, b = 6 * u * t, c = 3 * t * t;
    return v2_make(a * (p1.x - p0.x) + b * (p2.x - p1.x) + c * (p3.x - p2.x),
                   a * (p1.y - p0.y) + b * (p2.y - p1.y) + c * (p3.y - p2.y));
}

static v2 bezier_d2(v2 p0, v2 p1, v2 p2, v2 p3, float t)
{
    float u = 1.0f - t;
    return v2_make(6 * u * (p2.x - 2 * p1.x + p0.x) + 6 * t * (p3.x - 2 * p2.x + p1.x),
                   6 * u * (p2.y - 2 * p1.y + p0.y) + 6 * t * (p3.y - 2 * p2.y + p1.y));
}

/* Unit tangent at waypoint i: direction from the previous to the next
 * neighbour. Open ends use the single available neighbour. */
static v2 waypoint_tangent(const float (*xy)[2], int n, int i, bool closed)
{
    int prev = i - 1, next = i + 1;
    if (closed) {
        prev = (prev + n) % n;
        next = next % n;
    } else {
        if (prev < 0) prev = 0;
        if (next > n - 1) next = n - 1;
    }
    v2 a = v2_make(xy[prev][0], xy[prev][1]);
    v2 b = v2_make(xy[next][0], xy[next][1]);
    return v2_unit(v2_sub(b, a));
}

bool path_build(path_t *path, const float (*xy)[2], int n, bool closed,
                const path_params_t *k)
{
    path->count = 0;
    path->length = 0;
    if (n < 2) return false;

    /* A route that returns to its start (first == last) is a loop: use the
     * waypoints without the duplicate to compute tangents. */
    int ring = n;
    if (closed && fabsf(xy[0][0] - xy[n - 1][0]) < 1e-3f &&
        fabsf(xy[0][1] - xy[n - 1][1]) < 1e-3f)
        ring = n - 1;

    for (int i = 0; i < n - 1; ++i) {
        int i0 = i, i1 = i + 1;
        v2 p0 = v2_make(xy[i0][0], xy[i0][1]);
        v2 p3 = v2_make(xy[i1][0], xy[i1][1]);
        float chord = v2_len(v2_sub(p3, p0));
        v2 t0 = waypoint_tangent(xy, closed ? ring : n, i0 % (closed ? ring : n), closed);
        v2 t1 = waypoint_tangent(xy, closed ? ring : n, i1 % (closed ? ring : n), closed);
        v2 p1 = v2_add(p0, v2_mul(t0, chord * k->tangent_scale));
        v2 p2 = v2_sub(p3, v2_mul(t1, chord * k->tangent_scale));

        /* Dense sampling in t, then thinned by arclength below. */
        int steps = (int)ceilf(chord / (k->spacing_mm * 0.25f));
        if (steps < 8) steps = 8;
        for (int j = (i == 0 ? 0 : 1); j <= steps; ++j) {
            float t = (float)j / (float)steps;
            v2 p = bezier(p0, p1, p2, p3, t);
            v2 d1 = bezier_d1(p0, p1, p2, p3, t);
            v2 d2 = bezier_d2(p0, p1, p2, p3, t);
            float sp = v2_len(d1);
            float curv = sp > 1e-3f ? (d1.x * d2.y - d1.y * d2.x) / (sp * sp * sp) : 0.0f;

            path_point_t *last = path->count ? &path->pts[path->count - 1] : 0;
            float ds = last ? hypotf(p.x - last->x, p.y - last->y) : 0.0f;
            bool is_segment_end = (j == steps);
            if (last && ds < k->spacing_mm && !is_segment_end) continue;
            if (last && ds < 1e-3f) continue;
            if (path->count >= PATH_MAX_POINTS) return false;
            path_point_t *q = &path->pts[path->count++];
            q->x = p.x;
            q->y = p.y;
            q->s = last ? last->s + ds : 0.0f;
            q->curvature = curv;
        }
    }
    path->length = path->pts[path->count - 1].s;

    /* Speed profile: slower in curves, then limit the slope so the robot
     * brakes before a curve (backward pass) and speeds up gradually (forward). */
    for (int i = 0; i < path->count; ++i) {
        float kappa = fabsf(path->pts[i].curvature);
        float v = k->cruise_speed;
        if (kappa > 1e-6f) {
            float radius = 1.0f / kappa;
            if (radius < k->slow_radius_mm)
                v = k->cruise_speed * radius / k->slow_radius_mm;
        }
        if (v < k->min_speed) v = k->min_speed;
        path->pts[i].speed = v;
    }
    if (path->pts[path->count - 1].speed > k->end_speed)
        path->pts[path->count - 1].speed = k->end_speed;
    for (int i = path->count - 2; i >= 0; --i) {
        float ds = path->pts[i + 1].s - path->pts[i].s;
        float limit = path->pts[i + 1].speed + k->decel_per_mm * ds;
        if (path->pts[i].speed > limit) path->pts[i].speed = limit;
    }
    for (int i = 1; i < path->count; ++i) {
        float ds = path->pts[i].s - path->pts[i - 1].s;
        float limit = path->pts[i - 1].speed + k->accel_per_mm * ds;
        if (path->pts[i].speed > limit) path->pts[i].speed = limit;
    }
    return true;
}

int path_closest(const path_t *path, float x, float y, int from, int window)
{
    int best = from, end = from + window;
    if (end > path->count - 1) end = path->count - 1;
    float best_d2 = 1e30f;
    for (int i = from; i <= end; ++i) {
        float dx = path->pts[i].x - x, dy = path->pts[i].y - y;
        float d2 = dx * dx + dy * dy;
        if (d2 < best_d2) { best_d2 = d2; best = i; }
    }
    return best;
}

int path_lookahead_index(const path_t *path, int from, float dist)
{
    float target = path->pts[from].s + dist;
    int i = from;
    while (i < path->count - 1 && path->pts[i].s < target) ++i;
    return i;
}

float path_min_speed_ahead(const path_t *path, int from, float dist)
{
    float limit = path->pts[from].s + dist;
    float v = path->pts[from].speed;
    for (int i = from; i < path->count && path->pts[i].s <= limit; ++i)
        if (path->pts[i].speed < v) v = path->pts[i].speed;
    return v;
}
