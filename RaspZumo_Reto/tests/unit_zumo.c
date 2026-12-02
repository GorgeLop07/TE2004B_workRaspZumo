/* Host unit tests of the Zumo modules (the same .c files that run on the robot).
 * UT-01 odometry: encoder ticks -> distance and heading
 * UT-02 path: straight runs, U-turn radius, corner radius, end points
 * UT-03 drive: closed-loop trim equalises two wheels with different gains
 * UT-04 gradient: plane fit recovers a known reflectance gradient
 * UT-07 pose estimate: encoders between camera samples, latency compensation
 * UT-08 surveyed path: curvature from dense points (path_build_dense)
 * UT-09 drive to a point: trip to the gray centre and tone targets on a simulated robot
 * UT-10 gray-field survey: zigzag plan and drive
 * UT-11 localization without the camera: encoders + gray map (particle filter) */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "odometry.h"
#include "path.h"
#include "gradient.h"
#include "drive.h"
#include "pose_est.h"
#include "goto.h"
#include "graymap.h"
#include "localize.h"
#include "route_config.h"

int stub_left, stub_right;
void motors_set_speeds(int l, int r) { stub_left = l; stub_right = r; }

static int fails;
#define CHECK(name, cond, ...) do { int ok_ = (cond); printf("  [%s] %s: ", ok_ ? "PASS" : "FAIL", name); printf(__VA_ARGS__); printf("\n"); if (!ok_) ++fails; } while (0)

static void ut01(void)
{
    puts("UT-01 odometry (ODOM_MM_PER_TICK=0.123, drive track 98 mm, pivot track 146 mm)");
    odom_t o; odom_set(&o, 0, 0, 0);
    odom_update(&o, 1000, 1000, ODOM_MM_PER_TICK, ROUTE_TRACK_WIDTH_MM, ODOM_PIVOT_TRACK_MM);
    CHECK("straight 1000 ticks", fabsf(o.x_mm - 123.0f) < 0.01f && fabsf(o.y_mm) < 0.01f && fabsf(o.theta_rad) < 1e-6f,
          "x=%.3f mm (expected 123.000), y=%.3f, theta=%.5f rad", o.x_mm, o.y_mm, o.theta_rad);
    odom_set(&o, 0, 0, 0);
    int n = 0;  /* a full pivot: wheels move +-pi*track_pivot */
    float ticks = (float)M_PI * ODOM_PIVOT_TRACK_MM / ODOM_MM_PER_TICK;
    for (int i = 0; i < 100; ++i) { odom_update(&o, (int)(-ticks / 100), (int)(ticks / 100), ODOM_MM_PER_TICK, ROUTE_TRACK_WIDTH_MM, ODOM_PIVOT_TRACK_MM); ++n; }
    CHECK("pivot 360 deg", fabsf(o.theta_rad * 180.0f / (float)M_PI - 360.0f) < 3.0f && hypotf(o.x_mm, o.y_mm) < 2.0f,
          "theta=%.1f deg (expected 360 +-3), drift=%.2f mm", o.theta_rad * 180.0f / (float)M_PI, hypotf(o.x_mm, o.y_mm));
    odom_set(&o, 0, 0, 0);
    odom_update(&o, 500, 1500, ODOM_MM_PER_TICK, ROUTE_TRACK_WIDTH_MM, ODOM_PIVOT_TRACK_MM);
    float dth = (1500 - 500) * ODOM_MM_PER_TICK / ROUTE_TRACK_WIDTH_MM;
    CHECK("left arc", fabsf(o.theta_rad - dth) < 1e-4f && o.theta_rad > 0, "theta=%.4f rad (expected %.4f, CCW positive)", o.theta_rad, dth);
}

static path_params_t params(void)
{
    path_params_t p = { .spacing_mm = ROUTE_PATH_SPACING_MM, .corner_radius_mm = ROUTE_CORNER_RADIUS_MM,
        .cruise_speed = ROUTE_CRUISE_SPEED, .min_speed = ROUTE_MIN_SPEED, .slow_radius_mm = ROUTE_SLOW_RADIUS_MM,
        .decel_per_mm = ROUTE_DECEL_PER_MM, .accel_per_mm = ROUTE_ACCEL_PER_MM, .end_speed = ROUTE_END_SPEED };
    return p;
}

static void ut02(void)
{
    puts("UT-02 path generation");
    static path_t p;
    path_params_t pp = params();
    float xy[2][2] = { { 0, 0 }, { 1000, 0 } };
    CHECK("straight build", path_build(&p, (const float (*)[2])xy, 2, false, 0, &pp), "ok");
    CHECK("straight length", fabsf(p.length - 1000.0f) < 1.0f, "length=%.1f mm (expected 1000)", p.length);
    float maxk = 0; for (int i = 0; i < p.count; ++i) if (fabsf(p.pts[i].curvature) > maxk) maxk = fabsf(p.pts[i].curvature);
    CHECK("straight curvature", maxk == 0.0f, "max |curvature| = %.6f 1/mm", maxk);

    /* two parallel runs 200 mm apart joined by a U-turn: radius must be 100 mm, arc length pi*100 */
    float u[4][2] = { { 0, 0 }, { 0, 1000 }, { 200, 1000 }, { 200, 0 } };
    uint8_t seg[3] = { PATH_SEG_STRAIGHT, PATH_SEG_UTURN, PATH_SEG_STRAIGHT };
    CHECK("U-turn build", path_build(&p, (const float (*)[2])u, 4, false, seg, &pp), "ok");
    float rmin = 1e9f, kmax = 0;
    for (int i = 0; i < p.count; ++i) { float k = fabsf(p.pts[i].curvature); if (k > kmax) kmax = k; }
    rmin = 1.0f / kmax;
    float expect = 1000 + (float)M_PI * 100.0f + 1000;
    CHECK("U-turn radius", fabsf(rmin - 100.0f) < 1.0f, "min radius=%.1f mm (expected 100)", rmin);
    CHECK("U-turn length", fabsf(p.length - expect) < 8.0f, "length=%.1f mm (expected %.1f, tolerance 8 from the 15 mm sampling)", p.length, expect);
    CHECK("U-turn end point", hypotf(p.pts[p.count - 1].x - 200, p.pts[p.count - 1].y - 0) < 1.0f, "end=(%.1f, %.1f) expected (200, 0)",
          p.pts[p.count - 1].x, p.pts[p.count - 1].y);

    /* the real route */
    static float rxy[ROUTE_ORDER_COUNT][2];
    for (int i = 0; i < ROUTE_ORDER_COUNT; ++i) { rxy[i][0] = route_waypoints[route_order[i]].x_mm; rxy[i][1] = route_waypoints[route_order[i]].y_mm; }
    CHECK("route build", path_build(&p, (const float (*)[2])rxy, ROUTE_ORDER_COUNT, true, route_segment_type, &pp), "%d points, %.0f mm", p.count, p.length);
    kmax = 0; for (int i = 0; i < p.count; ++i) if (fabsf(p.pts[i].curvature) > kmax) kmax = fabsf(p.pts[i].curvature);
    CHECK("route min radius", 1.0f / kmax >= 50.0f, "min radius=%.0f mm (>= 49 mm, the half track, so no wheel must reverse)", 1.0f / kmax);
    CHECK("route start", hypotf(p.pts[0].x - rxy[0][0], p.pts[0].y - rxy[0][1]) < 0.5f, "start=(%.0f,%.0f) = P14", p.pts[0].x, p.pts[0].y);
    float vmin = 1e9f, vmax = 0;
    for (int i = 0; i < p.count; ++i) { if (p.pts[i].speed < vmin) vmin = p.pts[i].speed; if (p.pts[i].speed > vmax) vmax = p.pts[i].speed; }
    CHECK("speed profile", vmax <= ROUTE_CRUISE_SPEED + 0.5f && vmin >= ROUTE_END_SPEED - 0.5f, "speed range %.0f..%.0f PWM", vmin, vmax);
}

static void ut03(void)
{
    puts("UT-03 closed-loop wheel speed (simulated motors with the measured gains: left 0.055, right 0.059 ticks/PWM per 100 ms)");
    drive_t d; memset(&d, 0, sizeof d);
    absolute_time_t t = 0;
    drive_reset(&d, t);
    const float gl = 0.055f, gr = 0.059f;
    float e1 = 0, e10 = 0, e30 = 0;
    for (int k = 1; k <= 300; ++k) {
        drive_command(&d, 2000, 2000);
        t += 100000;
        float tl = abs(d.cmd_l) * gl, tr = abs(d.cmd_r) * gr;      /* ticks counted in this 100 ms */
        drive_add_ticks(&d, (int)lroundf(tl), (int)lroundf(tr));
        drive_feedback(&d, t, 0, 0);
        float e = 100.0f * fabsf(tl - tr) / (0.5f * (tl + tr));
        if (k == 1) e1 = e; if (k == 100) e10 = e; if (k == 300) e30 = e;
    }
    CHECK("wheel mismatch", e30 < 3.0f && e30 < e1, "left/right speed mismatch: %.1f %% at 0.1 s, %.1f %% at 10 s, %.1f %% at 30 s (limit 3 %% at 30 s)", e1, e10, e30);
    CHECK("trim limits", abs(d.trim_l) <= ROUTE_ENCODER_MAX_TRIM && abs(d.trim_r) <= ROUTE_ENCODER_MAX_TRIM, "trim=%d,%d (limit +-%d)", d.trim_l, d.trim_r, ROUTE_ENCODER_MAX_TRIM);
    drive_stop(&d);
    CHECK("stop", stub_left == 0 && stub_right == 0, "motors=%d,%d", stub_left, stub_right);
    memset(&d, 0, sizeof d); drive_reset(&d, 0);
    drive_command(&d, 9000, -9000);
    CHECK("clamp", stub_left == ROUTE_MAX_SPEED && stub_right == -ROUTE_MAX_SPEED, "9000 -> %d, -9000 -> %d (cap %d)", stub_left, stub_right, ROUTE_MAX_SPEED);
}

static void ut04(void)
{
    puts("UT-04 reflectance gradient (plane fit)");
    grad_window_t w; grad_reset(&w, 100);
    const float gx = 0.004f, gy = -0.002f;      /* units per mm */
    srand(3);
    for (int i = 0; i < 100; ++i) {
        float x = (rand() % 400) - 200, y = (rand() % 400) - 200;
        float noise = ((rand() % 2001) - 1000) * 1e-5f;
        grad_add(&w, x, y, gx * x + gy * y + noise);
    }
    float fx, fy, spread;
    bool ok = grad_fit(&w, 1.0f, &fx, &fy, &spread);
    float ang_true = atan2f(gy, gx) * 57.29578f, ang = atan2f(fy, fx) * 57.29578f;
    CHECK("fit", ok && fabsf(ang - ang_true) < 2.0f && fabsf(hypotf(fx, fy) - hypotf(gx, gy)) / hypotf(gx, gy) < 0.05f,
          "gradient angle %.1f deg (true %.1f), magnitude %.5f (true %.5f)", ang, ang_true, hypotf(fx, fy), hypotf(gx, gy));
    grad_reset(&w, 100);
    for (int i = 0; i < 3; ++i) grad_add(&w, i, i, 0);
    CHECK("too few samples", !grad_fit(&w, 1.0f, &fx, &fy, &spread), "3 samples -> rejected");
}

/* Robot driving +X at 400 mm/s; the camera reports the pose 250 ms late with a 30 mm lateral offset.
 * The estimate must follow the encoders between samples and converge to the true pose (not to the
 * late camera position) when the camera sample is applied at the time it was taken. */
static void ut07(void)
{
    puts("UT-07 pose estimate (encoders every 10 ms + late camera samples)");
    const pose_est_params_t p = { .mm_per_tick = 0.125f, .track_drive_mm = 100.0f, .track_pivot_mm = 146.0f,
                                  .gain_xy = 0.5f, .gain_th = 0.3f, .jump_mm = 150.0f };
    static pose_est_t e;
    pose_est_reset(&e, 0, 0.0f, 30.0f, 0.0f);     /* starts 30 mm off in y */
    const int ticks = 32;                         /* 32 x 0.125 = 4 mm per 10 ms = 400 mm/s */
    float x, y, th, err_late = 0, err_naive = 0;
    for (int k = 1; k <= 300; ++k) {
        uint32_t t = k * 10;
        pose_est_odometry(&e, &p, t, ticks, ticks);
        if (k % 20 == 0 && t >= 250) {            /* a camera sample every 200 ms, taken 250 ms ago */
            uint32_t tm = t - 250;
            pose_est_camera(&e, &p, tm, tm * 0.4f, 0.0f, 0.0f);
        }
    }
    pose_est_get(&e, &x, &y, &th);
    err_late = hypotf(x - 3000 * 0.4f, y);
    err_naive = 250 * 0.4f;                       /* using the camera pose as current: 100 mm behind */
    CHECK("latency compensated", err_late < 3.0f, "error %.1f mm after 3 s (camera taken as current would be %.0f mm off)", err_late, err_naive);
    CHECK("offset removed", fabsf(y) < 1.0f, "y=%.2f mm (started 30 mm off)", y);

    /* a quarter turn left on the encoders alone (left wheel stopped, right wheel moving) */
    pose_est_reset(&e, 0, 0, 0, 0);
    float right_ticks = (float)M_PI / 2 * p.track_drive_mm / p.mm_per_tick;
    for (int k = 1; k <= 50; ++k) pose_est_odometry(&e, &p, k * 10, 0, (int)lroundf(right_ticks / 50));
    pose_est_get(&e, &x, &y, &th);
    CHECK("arc on encoders", fabsf(th * 180 / (float)M_PI - 90.0f) < 2.0f, "heading %.1f deg after a left arc (expected 90)", th * 180 / (float)M_PI);

    /* a big disagreement (robot lifted and moved) restarts the estimate at the camera pose */
    pose_est_camera(&e, &p, 500, 1000.0f, 1000.0f, 0.0f);
    pose_est_get(&e, &x, &y, &th);
    CHECK("jump", hypotf(x - 1000, y - 1000) < 1.0f, "estimate (%.0f, %.0f) after a 1.4 m jump (expected 1000, 1000)", x, y);
}

/* A surveyed line: 300 mm straight, then a left semicircle of radius 100 mm, sampled every ~15 mm
 * with +-1 mm of survey noise. The curvature must come out ~0 on the straight and ~+0.01 in the arc. */
static void ut08(void)
{
    puts("UT-08 surveyed path (path_build_dense)");
    static int16_t xy[64][2];
    int n = 0;
    srand(5);
    for (int i = 0; i <= 20; ++i, ++n) { xy[n][0] = (int16_t)((rand() % 3) - 1); xy[n][1] = (int16_t)(i * 15); }
    for (int i = 1; i <= 21; ++i, ++n) {                       /* centre (-100, 300), from angle 0 to pi */
        float a = (float)M_PI * i / 21.0f;
        xy[n][0] = (int16_t)lroundf(-100.0f + 100.0f * cosf(a));
        xy[n][1] = (int16_t)lroundf(300.0f + 100.0f * sinf(a));
    }
    static path_t p;
    path_params_t pp = params();
    CHECK("build", path_build_dense(&p, (const int16_t (*)[2])xy, n, &pp), "%d points, %.0f mm", p.count, p.length);
    float ks = 0, ka = 0;
    for (int i = 4; i <= 16; ++i) ks = fmaxf(ks, fabsf(p.pts[i].curvature));
    for (int i = 26; i <= 36; ++i) ka += p.pts[i].curvature / 11.0f;
    CHECK("straight", ks < 0.002f, "max |curvature| on the straight %.4f 1/mm (R > 500 mm)", ks);
    CHECK("arc", fabsf(ka - 0.01f) < 0.0015f, "mean curvature in the arc %.4f 1/mm (expected +0.0100, R = 100 mm, CCW)", ka);
    CHECK("slower in the arc", p.pts[31].speed < p.pts[5].speed, "speed %.0f in the arc vs %.0f on the straight", p.pts[31].speed, p.pts[5].speed);
}

/* UT-09: drive to a point (goto.c) on a simulated robot: the trip from P14 to the gray centre and the
 * tone targets. The left motor is 7 % weaker and turning in place slips (wider effective track), as
 * measured on the track; the controller only sees the true pose plus heading noise. */
static float sim_dev;   /* largest distance from the line during the last line-mode run */

static int goto_sim(float *px, float *py, float *pth, float tx, float ty, float speed, float noise_deg, float *final_mm, float *secs,
                    const float *from)
{
    float x = *px, y = *py, th = *pth;
    goto_params_t p = {
        .cruise = speed, .min_speed = CENTER_MIN_SPEED, .slow_mm = GOTO_SLOW_MM, .capture_mm = GRAY_TARGET_CAPTURE_MM,
        .pivot_speed = GOTO_PIVOT_SPEED, .align_enter_deg = GOTO_ALIGN_ENTER_DEG, .align_exit_deg = GOTO_ALIGN_EXIT_DEG,
        .look_min_mm = ROUTE_LOOKAHEAD_MIN_MM, .max_curvature = ROUTE_MAX_CURVATURE, .track_mm = ROUTE_TRACK_WIDTH_MM,
        .turn_gain_left = ROUTE_TURN_GAIN_LEFT, .turn_gain_right = ROUTE_TURN_GAIN_RIGHT,
    };
    const float mm_s_per_pwm = ROUTE_ENCODER_TICKS_PER_PWM_100MS * 10.0f * ROUTE_EST_MM_PER_TICK, dt = 0.01f;
    goto_state_t s;
    if (from) goto_start_line(&s, from[0], from[1], tx, ty); else goto_start(&s, tx, ty);
    sim_dev = 0.0f;
    for (int i = 0; i < 3000; ++i) {
        goto_out_t o;
        float n = noise_deg * ((float)rand() / RAND_MAX - 0.5f) * 2.0f * (float)M_PI / 180.0f;
        goto_step(&p, &s, x, y, th + n, &o);
        if (o.arrived) { *final_mm = hypotf(tx - x, ty - y); *secs = i * dt; *px = x; *py = y; *pth = th; return 1; }
        float vl = 0.93f * o.left * mm_s_per_pwm, vr = o.right * mm_s_per_pwm;
        float track = o.pivot ? ODOM_PIVOT_TRACK_MM : ROUTE_EST_TRACK_MM;
        float v = 0.5f * (vl + vr), w = (vr - vl) / track;
        x += v * cosf(th + 0.5f * w * dt) * dt;
        y += v * sinf(th + 0.5f * w * dt) * dt;
        th += w * dt;
        if (from && i > 150) {   /* after the first 1.5 s (turning onto the lane) */
            float ux = tx - from[0], uy = ty - from[1], l = hypotf(ux, uy);
            float dev = fabsf((x - from[0]) * uy - (y - from[1]) * ux) / l;
            if (dev > sim_dev) sim_dev = dev;
        }
    }
    *final_mm = hypotf(tx - x, ty - y);
    *secs = 30.0f;
    *px = x; *py = y; *pth = th;
    return 0;
}

static int goto_run(float x, float y, float th_deg, float tx, float ty, float noise_deg, float *final_mm, float *secs)
{
    float th = th_deg * (float)M_PI / 180.0f;
    srand(7);
    return goto_sim(&x, &y, &th, tx, ty, 1300, noise_deg, final_mm, secs, NULL);
}

static void ut09(void)
{
    puts("UT-09 drive to a point (goto.c): simulated robot, left motor 7 % weaker, pivot slip, +-3 deg heading noise");
    struct { const char *name; float x, y, th, tx, ty; } c[] = {
        { "P14 -> gray centre", -420, 100, 180, GRAY_CENTER_X_MM, GRAY_CENTER_Y_MM },
        { "centre -> white", GRAY_CENTER_X_MM, GRAY_CENTER_Y_MM, 90, GRAY_WHITE_X_MM, GRAY_WHITE_Y_MM },
        { "centre -> black", GRAY_CENTER_X_MM, GRAY_CENTER_Y_MM, 90, GRAY_BLACK_X_MM, GRAY_BLACK_Y_MM },
        { "white -> black", GRAY_WHITE_X_MM, GRAY_WHITE_Y_MM, -60, GRAY_BLACK_X_MM, GRAY_BLACK_Y_MM },
        { "target behind the robot", 0, 0, 0, -300, 10 },
    };
    for (unsigned i = 0; i < sizeof c / sizeof c[0]; ++i) {
        float d, t;
        int ok = goto_run(c[i].x, c[i].y, c[i].th, c[i].tx, c[i].ty, 3.0f, &d, &t);
        CHECK(c[i].name, ok && d < 2.0f * GRAY_TARGET_CAPTURE_MM, "arrived=%d, %.0f mm from the target after %.1f s (limit %d mm)",
              ok, d, t, 2 * GRAY_TARGET_CAPTURE_MM);
    }
}

/* UT-10: the gray-field survey (key M): multi-pass lane plan and the whole drive (lanes in line mode)
 * on the same simulated robot. */
static void ut10(void)
{
    puts("UT-10 gray-field survey: multi-pass plan (graymap.c), lanes driven in line mode (goto.c) on the simulated robot");
    static float wp[GRAYMAP_MAX_WP][2];
    float x0 = GRAYMAP_X0_MM + GRAYMAP_MARGIN_MM, x1 = GRAYMAP_X1_MM - GRAYMAP_MARGIN_MM;
    float y0 = GRAYMAP_Y0_MM + GRAYMAP_MARGIN_MM, y1 = GRAYMAP_Y1_MM - GRAYMAP_MARGIN_MM;
    int n = graymap_plan(x0, x1, y0, y1, GRAYMAP_LANE_MM, GRAYMAP_PASSES, wp, GRAYMAP_MAX_WP);
    int lx = (int)((y1 - y0) / GRAYMAP_LANE_MM) + 1, ly = (int)((x1 - x0) / GRAYMAP_LANE_MM) + 1;
    int lx2 = (int)((y1 - y0 - 0.5f * GRAYMAP_LANE_MM) / GRAYMAP_LANE_MM) + 1;
    int expect = 2 * (lx + ly + lx2);
    CHECK("plan", n == expect && wp[1][1] == wp[0][1] && wp[2 * lx + 1][0] == wp[2 * lx][0]
          && wp[2 * (lx + ly)][1] == y0 + 0.5f * GRAYMAP_LANE_MM,
          "%d points: %d lanes along X, %d along Y, %d along X shifted half a lane", n, lx, ly, lx2);
    float x = GRAY_CENTER_X_MM, y = GRAY_CENTER_Y_MM, th = (float)M_PI / 2, total = 0, worst = 0, dev = 0, length = 0;
    int reached = 0;
    srand(11);
    for (int i = 0; i < n; ++i) {
        float d, t;
        const float *from = (i % 2 == 1) ? wp[i - 1] : NULL;
        reached += goto_sim(&x, &y, &th, wp[i][0], wp[i][1], GRAYMAP_SPEED, 3.0f, &d, &t, from);
        total += t;
        if (from) {
            length += hypotf(wp[i][0] - from[0], wp[i][1] - from[1]);
            if (sim_dev > dev) dev = sim_dev;
        } else if (d > worst) worst = d;
    }
    float samples = length / GRAYMAP_SAMPLE_MM;
    CHECK("drive", reached == n && dev < 25.0f && samples < GRAYMAP_MAX_SAMPLES,
          "%d/%d points reached in %.0f s; lanes stay within %.0f mm of their line; %.1f m of lanes -> %.0f samples (buffer %d)",
          reached, n, total, dev, length / 1000.0f, samples, GRAYMAP_MAX_SAMPLES);
}

/* UT-11: localization without the camera. A simulated robot drives centre -> black -> white -> centre
 * steering ONLY on its estimate. Truth: encoders 2 % short, drive track 120 mm, pivot track 109 mm (the
 * odometry assumes 115 / 125), left motor 7 % weaker; readings = gray map + sensor offsets + 5 us noise.
 * Compared with the same drive on the encoders alone. */
static void blind_run(bool use_gray, bool use_gyro, float err_mm[3], float spread[3])
{
    static const float lat[5] = GRAY_SENSOR_LAT_MM, off[5] = GRAY_SENSOR_OFFSET_US;
    pf_params_t pp = { .fwd_mm = GRAY_SENSOR_FORWARD_MM, .lat_mm = lat, .off_us = off, .ds_k = LOC_DS_K,
                       .ds_min_mm = LOC_DS_MIN_MM, .drive_th_k = LOC_DRIVE_TH_K, .th_per_mm = LOC_TH_PER_MM,
                       .pivot_th_k = LOC_PIVOT_TH_K, .meas_min_us = LOC_MEAS_MIN_US, .meas_k = LOC_MEAS_K,
                       .temper = LOC_TEMPER, .jitter_mm = LOC_JITTER_MM };
    if (use_gyro) { pp.drive_th_k = pp.pivot_th_k = LOC_GYRO_TH_K; pp.th_per_mm = LOC_GYRO_TH_PER_MM; }
    goto_params_t gp = {
        .cruise = GRAY_TARGET_SPEED, .min_speed = CENTER_MIN_SPEED, .slow_mm = GOTO_SLOW_MM, .capture_mm = GRAY_TARGET_CAPTURE_MM,
        .pivot_speed = GOTO_PIVOT_SPEED, .align_enter_deg = GOTO_ALIGN_ENTER_DEG, .align_exit_deg = GOTO_ALIGN_EXIT_DEG,
        .look_min_mm = ROUTE_LOOKAHEAD_MIN_MM, .max_curvature = ROUTE_MAX_CURVATURE, .track_mm = ROUTE_TRACK_WIDTH_MM,
        .turn_gain_left = ROUTE_TURN_GAIN_LEFT, .turn_gain_right = ROUTE_TURN_GAIN_RIGHT,
    };
    const float tg[3][2] = { { GRAY_BLACK_X_MM, GRAY_BLACK_Y_MM }, { GRAY_WHITE_X_MM, GRAY_WHITE_Y_MM }, { GRAY_CENTER_X_MM, GRAY_CENTER_Y_MM } };
    const float mm_s_per_pwm = ROUTE_ENCODER_TICKS_PER_PWM_100MS * 10.0f * ROUTE_EST_MM_PER_TICK, dt = 0.01f;
    static pf_t pf;
    float x = GRAY_CENTER_X_MM, y = GRAY_CENTER_Y_MM, th = (float)M_PI / 2;
    pf_init(&pf, 3, x, y, th, 15.0f, 0.05f);
    uint32_t rng = 99;
    float ex = x, ey = y, eth = th, sp = 0, acc_ds = 0, acc_dth = 0;
    bool acc_piv = false;
    for (int k = 0; k < 3; ++k) {
        goto_state_t g;
        goto_start(&g, tg[k][0], tg[k][1]);
        for (int i = 0; i < 4000; ++i) {
            goto_out_t o;
            goto_step(&gp, &g, ex, ey, eth, &o);
            if (o.arrived) break;
            float wl = 0.93f * o.left * mm_s_per_pwm * dt, wr = o.right * mm_s_per_pwm * dt;   /* true wheel travel */
            bool piv = o.pivot;
            float tds = 0.5f * (wl + wr), tdth = (wr - wl) / (piv ? 109.0f : 120.0f);
            x += tds * cosf(th + 0.5f * tdth); y += tds * sinf(th + 0.5f * tdth); th += tdth;
            float ol = 0.98f * wl, orr = 0.98f * wr;                                            /* what the encoders say */
            acc_ds += piv ? 0.0f : 0.5f * (ol + orr);
            acc_dth += use_gyro ? 1.01f * tdth + 0.2f * (float)M_PI / 180.0f * dt          /* gyro: 1 % scale, 0.2 deg/s bias */
                                : (orr - ol) / (piv ? LOC_PIVOT_TRACK_MM : ROUTE_EST_TRACK_MM);
            acc_piv |= piv;
            if (i % 5 == 4) {                                                                   /* Locate task: 50 ms */
                pf_predict(&pf, &pp, acc_ds, acc_dth, acc_piv);
                acc_ds = acc_dth = 0; acc_piv = false;
                if (use_gray && i % 10 == 9) {
                    uint32_t us[5];
                    for (int j = 0; j < 5; ++j) {
                        float c = cosf(th), s = sinf(th);
                        float m = pf_map_us(x + GRAY_SENSOR_FORWARD_MM * c - lat[j] * s, y + GRAY_SENSOR_FORWARD_MM * s + lat[j] * c);
                        float n = 0; for (int q = 0; q < 4; ++q) { rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; n += (rng >> 8) / 16777216.0f; }
                        float v = (m < 0 ? 60.0f : m) + off[j] + 5.0f * (n - 2.0f) * 1.732f;
                        us[j] = v < 5 ? 5u : (uint32_t)v;
                    }
                    pf_update(&pf, &pp, us);
                }
                pf_estimate(&pf, &ex, &ey, &eth, &sp);
            }
        }
        err_mm[k] = hypotf(x - tg[k][0], y - tg[k][1]);
        spread[k] = sp;
    }
}

static void ut11(void)
{
    puts("UT-11 localization without the camera (localize.c, real gray map): centre -> black -> white -> centre");
    float eg[3], sg[3], eo[3], so[3], ey[3], sy[3], ez[3], sz[3];
    blind_run(false, false, eo, so);
    blind_run(true, false, eg, sg);
    blind_run(false, true, ez, sz);
    blind_run(true, true, ey, sy);
    const char *nm[3] = { "black", "white", "centre" };
    puts("    true error at each target [mm]:   encoders | encoders+gray | gyro | gyro+gray (spread)");
    for (int k = 0; k < 3; ++k)
        printf("    %-6s %33.0f %15.0f %6.0f %6.0f (%3.0f)\n", nm[k], eo[k], eg[k], ez[k], ey[k], sy[k]);
    CHECK("gray map helps at the dark corner", eg[0] < eo[0] && ey[0] < 60.0f, "%.0f mm (gyro+gray) / %.0f (enc+gray) vs %.0f on encoders alone", ey[0], eg[0], eo[0]);
    CHECK("gyro + gray: whole trip", ey[1] < 120.0f && ey[2] < 120.0f, "white %.0f mm, back at the centre %.0f mm after ~3 m without camera", ey[1], ey[2]);
}

int main(void)
{
    ut01(); ut02(); ut03(); ut04(); ut07(); ut08(); ut09(); ut10(); ut11();
    printf("\n%s (%d failing checks)\n", fails ? "SOME TESTS FAILED" : "ALL TESTS PASSED", fails);
    return fails != 0;
}
