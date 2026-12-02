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

/* Appends a sample, thinning by arclength (always keeps `force`d points). */
static bool emit_point(path_t *path, v2 p, float curv, float spacing, bool force)
{
    path_point_t *last = path->count ? &path->pts[path->count - 1] : 0;
    float ds = last ? hypotf(p.x - last->x, p.y - last->y) : 0.0f;
    if (last && ds < spacing && !force) return true;
    if (last && ds < 1e-3f) return true;
    if (path->count >= PATH_MAX_POINTS) return false;
    path_point_t *q = &path->pts[path->count++];
    q->x = p.x;
    q->y = p.y;
    q->s = last ? last->s + ds : 0.0f;
    q->curvature = curv;
    return true;
}

static bool emit_line(path_t *path, v2 a, v2 b, float spacing)
{
    float len = v2_len(v2_sub(b, a));
    int steps = (int)ceilf(len / spacing);
    if (steps < 1) steps = 1;
    for (int j = 0; j <= steps; ++j) {
        v2 p = v2_add(a, v2_mul(v2_sub(b, a), (float)j / (float)steps));
        if (!emit_point(path, p, 0.0f, spacing, j == steps)) return false;
    }
    return true;
}

/* Circular arc: centre c, start offset s0 (from the centre), signed sweep (+ = CCW). */
static bool emit_arc(path_t *path, v2 c, v2 s0, float sweep, float spacing)
{
    float r = v2_len(s0);
    if (r < 1e-3f) return false;
    int steps = (int)ceilf(fabsf(sweep) * r / (spacing * 0.5f));
    if (steps < 4) steps = 4;
    float curv = (sweep >= 0 ? 1.0f : -1.0f) / r;
    for (int j = 1; j <= steps; ++j) {
        float th = sweep * (float)j / (float)steps, cs = cosf(th), sn = sinf(th);
        v2 p = v2_make(c.x + s0.x * cs - s0.y * sn, c.y + s0.x * sn + s0.y * cs);
        if (!emit_point(path, p, curv, spacing, j == steps)) return false;
    }
    return true;
}

static v2 rot90(v2 a) { return v2_make(-a.y, a.x); }
static void speed_profile(path_t *path, const path_params_t *k);
static float cross2(v2 a, v2 b) { return a.x * b.y - a.y * b.x; }
static float dot2(v2 a, v2 b) { return a.x * b.x + a.y * b.y; }

/* The waypoints are paired into straight "runs" (segments of type STRAIGHT: the
 * line through the two waypoints, driven as an exact straight line at cruise
 * speed). Between two runs a connector segment joins them:
 *  - UTURN : semicircle of radius = half the distance between the two runs
 *            (the end waypoint of run A and the start waypoint of run B lie on
 *            the black line at the two sides of the turn);
 *  - CORNER: circular arc of radius corner_radius_mm tangent to both runs.
 * The path starts at xy[0] and ends at xy[n-1]. If it ends with a connector,
 * the following run is the first run again (closed lap). */
bool path_build(path_t *path, const float (*xy)[2], int n, bool closed,
                const uint8_t *seg, const path_params_t *k)
{
    path->count = 0;
    path->length = 0;
    if (n < 2) return false;
    float sp = k->spacing_mm;

    if (seg == 0) {                                   /* plain polyline */
        for (int i = 0; i < n - 1; ++i)
            if (!emit_line(path, v2_make(xy[i][0], xy[i][1]), v2_make(xy[i + 1][0], xy[i + 1][1]), sp)) return false;
    } else {
        v2 S = v2_make(xy[0][0], xy[0][1]);
        int i = 0;                                    /* index of the current run */
        while (true) {
            if (seg[i] != PATH_SEG_STRAIGHT) return false;
            v2 a0 = v2_make(xy[i][0], xy[i][1]), a1 = v2_make(xy[i + 1][0], xy[i + 1][1]);
            int j = i + 1;                            /* connector segment */
            if (j >= n - 1) {                         /* no connector: run to its end */
                if (!emit_line(path, S, a1, sp)) return false;
                break;
            }
            int kidx = j + 1;                         /* next run (or the first one again) */
            bool last = (kidx >= n - 1);
            if (last && !closed) return false;
            v2 b0 = last ? v2_make(xy[0][0], xy[0][1]) : v2_make(xy[kidx][0], xy[kidx][1]);
            v2 b1 = last ? v2_make(xy[1][0], xy[1][1]) : v2_make(xy[kidx + 1][0], xy[kidx + 1][1]);
            v2 da = v2_unit(v2_sub(a1, a0)), db = v2_unit(v2_sub(b1, b0));
            v2 E, X;                                  /* connector entry and exit points */
            if (seg[j] == PATH_SEG_UTURN) {
                v2 u = v2_unit(v2_sub(da, db));       /* direction of travel at the apex */
                v2 d = v2_sub(b0, a1);
                float along = dot2(d, u);
                v2 lat = v2_sub(d, v2_mul(u, along));
                float w = v2_len(lat);
                if (w < 1.0f) return false;
                v2 nrm = v2_mul(lat, 1.0f / w);
                E = v2_add(a1, v2_mul(u, along > 0 ? along : 0.0f));
                X = v2_add(E, lat);
                if (!emit_line(path, S, E, sp)) return false;
                float sgn = cross2(u, nrm) > 0 ? 1.0f : -1.0f;
                v2 c = v2_add(E, v2_mul(nrm, w * 0.5f));
                if (!emit_arc(path, c, v2_mul(nrm, -w * 0.5f), sgn * 3.14159265f, sp)) return false;
            } else if (seg[j] == PATH_SEG_CORNER) {
                float cr = cross2(da, db);
                if (fabsf(cr) < 1e-3f) return false;
                float t = cross2(v2_sub(b0, a0), db) / cr;
                v2 I = v2_add(a0, v2_mul(da, t));     /* intersection of the two lines */
                float phi = acosf(fmaxf(-1.0f, fminf(1.0f, dot2(da, db))));
                float T = k->corner_radius_mm * tanf(phi * 0.5f);
                float sgn = cr > 0 ? 1.0f : -1.0f;
                E = v2_sub(I, v2_mul(da, T));
                X = v2_add(I, v2_mul(db, T));
                if (!emit_line(path, S, E, sp)) return false;
                v2 nA = v2_mul(rot90(da), sgn);
                v2 c = v2_add(E, v2_mul(nA, k->corner_radius_mm));
                if (!emit_arc(path, c, v2_mul(nA, -k->corner_radius_mm), sgn * phi, sp)) return false;
            } else {
                return false;
            }
            S = X;
            if (last) {                               /* finish on the last waypoint if it is ahead */
                v2 pe = v2_make(xy[n - 1][0], xy[n - 1][1]);
                if (dot2(v2_sub(pe, X), db) > 1.0f && !emit_line(path, X, pe, sp)) return false;
                break;
            }
            i = kidx;
        }
    }
    if (path->count < 2) return false;
    path->length = path->pts[path->count - 1].s;
    speed_profile(path, k);
    return true;
}

/* Surveyed route: points measured with the camera along the real line and resampled (~15 mm) on the
 * PC (host_test/survey_to_route.py). The curvature comes from the points themselves: the circle
 * through the point and its neighbours CURV_SPAN samples back and ahead (~45 mm each way, which also
 * averages the survey noise). */
#define CURV_SPAN 3
bool path_build_dense(path_t *path, const int16_t (*xy)[2], int n, const path_params_t *k)
{
    path->count = 0;
    path->length = 0;
    if (n < 2 * CURV_SPAN + 1 || n > PATH_MAX_POINTS) return false;
    for (int i = 0; i < n; ++i) {
        path_point_t *q = &path->pts[i];
        q->x = xy[i][0];
        q->y = xy[i][1];
        q->s = i ? path->pts[i - 1].s + hypotf(q->x - path->pts[i - 1].x, q->y - path->pts[i - 1].y) : 0.0f;
    }
    path->count = n;
    for (int i = 0; i < n; ++i) {
        int a = i - CURV_SPAN < 0 ? 0 : i - CURV_SPAN, b = i + CURV_SPAN > n - 1 ? n - 1 : i + CURV_SPAN;
        if (a == i) b = a + 2 * CURV_SPAN;                    /* ends: use a one-sided window */
        if (b == i) a = b - 2 * CURV_SPAN;
        int m = (a + b) / 2;
        v2 p0 = v2_make(path->pts[a].x, path->pts[a].y), p1 = v2_make(path->pts[m].x, path->pts[m].y);
        v2 p2 = v2_make(path->pts[b].x, path->pts[b].y);
        float d01 = v2_len(v2_sub(p1, p0)), d12 = v2_len(v2_sub(p2, p1)), d02 = v2_len(v2_sub(p2, p0));
        float den = d01 * d12 * d02;                          /* Menger curvature: 2 sin(angle) / chord */
        path->pts[i].curvature = den > 1e-3f ? 2.0f * cross2(v2_sub(p1, p0), v2_sub(p2, p1)) / den : 0.0f;
    }
    path->length = path->pts[n - 1].s;
    speed_profile(path, k);
    return true;
}

/* Speed profile: slower in curves, then limit the slope so the robot
 * brakes before a curve (backward pass) and speeds up gradually (forward). */
static void speed_profile(path_t *path, const path_params_t *k)
{
    for (int i = 0; i < path->count; ++i) {
        float kappa = fabsf(path->pts[i].curvature);
        float v = k->cruise_speed;
        if (kappa > 1e-6f) {
            float radius = 1.0f / kappa;
            if (radius < k->slow_radius_mm)   /* lateral-acceleration limit: v ~ sqrt(R) */
                v = k->cruise_speed * sqrtf(radius / k->slow_radius_mm);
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
