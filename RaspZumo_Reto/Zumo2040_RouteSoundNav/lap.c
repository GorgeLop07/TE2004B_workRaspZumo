#include "robot.h"
#include <stdio.h>
#include <stdlib.h>
#include "motors.h"

/* Path speed profile for a chosen lap cruise speed. Min speed, braking/acceleration per mm and the
 * straight-line pure-pursuit lookahead all scale with cruise/ROUTE_SPEED_REF. */
static path_params_t lap_params(int cruise)
{
    float k = (float)cruise / ROUTE_SPEED_REF;
    path_params_t p = {
        .spacing_mm = ROUTE_PATH_SPACING_MM, .corner_radius_mm = ROUTE_CORNER_RADIUS_MM,
        .cruise_speed = (float)cruise, .min_speed = ROUTE_MIN_SPEED * k,
        .slow_radius_mm = ROUTE_SLOW_RADIUS_MM, .decel_per_mm = ROUTE_DECEL_PER_MM * k,
        .accel_per_mm = ROUTE_ACCEL_PER_MM * k, .end_speed = ROUTE_END_SPEED,
    };
    return p;
}

static bool build_lap(robot_t *r)
{
    path_params_t pp = lap_params(r->lap_cruise);
    if (!path_build(&r->path, (const float (*)[2])r->route_xy, ROUTE_ORDER_COUNT, true,
                    route_segment_type, &pp))
        return false;
    int from = 0;
    for (int i = 0; i < ROUTE_ORDER_COUNT; ++i) {
        from = path_closest(&r->path, r->route_xy[i][0], r->route_xy[i][1], from, r->path.count);
        if (i == ROUTE_ORDER_COUNT - 1) from = r->path.count - 1;
        r->wp_path_idx[i] = from;
    }
    return true;
}

bool lap_init(robot_t *r)
{
    for (int i = 0; i < ROUTE_ORDER_COUNT; ++i) {
        r->route_xy[i][0] = route_waypoints[route_order[i]].x_mm;
        r->route_xy[i][1] = route_waypoints[route_order[i]].y_mm;
    }
    r->lap_cruise = ROUTE_CRUISE_SPEED;
    r->lap_k = 1.0f;
    r->ap = &r->path;
    r->phase = PHASE_LAP;
    return build_lap(r);
}

void lap_request_start(robot_t *r)
{
    float x0 = route_waypoints[route_order[0]].x_mm, y0 = route_waypoints[route_order[0]].y_mm;
    float d = r->have_pose ? dist_to(&r->pose, x0, y0) : -1.0f;
    printf("Start requested: encoders=%s pose_fresh=%d status=0x%02X dist_to_P14=%.0f mm (limit %u)\n",
           r->encoders_ready ? "ok" : "FAIL", r->pose_fresh, r->pose.status, d, ROUTE_START_RADIUS_MM);
    if (!r->encoders_ready) { printf("Start refused: wheel encoder initialization failed.\n"); return; }
    if (!r->pose_fresh) { printf("Start refused: waiting for valid, fresh CAN pose sequence.\n"); return; }
    if (d > ROUTE_START_RADIUS_MM) { printf("Start refused: P14 distance %.0f mm (limit %u mm).\n", d, ROUTE_START_RADIUS_MM); return; }

    r->lap_k = (float)r->lap_cruise / ROUTE_SPEED_REF;
    if (!build_lap(r)) { printf("Path rebuild failed.\n"); return; }
    r->phase = PHASE_LAP;
    r->ap = &r->path;
    r->path_idx = 0;
    r->next_wp = 1;
    r->pivoting = false;
    runlog_reset(&r->runlog);
    drive_reset(&r->drive, r->now);
    r->state = RUNNING;
    printf("Route start accepted at P14 (lap cruise %d PWM). Heading=%.1f deg. Waiting for the next camera sample...\n",
           r->lap_cruise, r->pose.angle_ddeg / 10.0f);
}

/* One control step, run for every new camera sample: progress along the path, stop
 * conditions and pure pursuit -> wheel commands. */
static void follow_sample(robot_t *r)
{
    const path_t *ap = r->ap;
    const lp_data_t *pose = &r->pose;
    int32_t win_l, win_r;
    drive_feedback(&r->drive, get_absolute_time(), &win_l, &win_r);

    r->path_idx = path_closest(ap, pose->x_mm, pose->y_mm, r->path_idx, ROUTE_SEARCH_WINDOW_PTS);
    int idx = r->path_idx;
    int next_i = idx < ap->count - 1 ? idx + 1 : idx;
    int prev_i = idx < ap->count - 1 ? idx : idx - 1;
    float tx = ap->pts[next_i].x - ap->pts[prev_i].x, ty = ap->pts[next_i].y - ap->pts[prev_i].y;
    float tlen = hypotf(tx, ty);
    float signed_xte = tlen > 1e-3f ?   /* + = robot to the left of the path direction */
        (tx * (pose->y_mm - ap->pts[idx].y) - ty * (pose->x_mm - ap->pts[idx].x)) / tlen : 0.0f;
    float cross_track = hypotf(pose->x_mm - ap->pts[idx].x, pose->y_mm - ap->pts[idx].y);

    while (r->phase == PHASE_LAP && r->next_wp < ROUTE_ORDER_COUNT && idx >= r->wp_path_idx[r->next_wp]) {
        printf("Passed %s (seq=%u, off path %.0f mm).\n", route_waypoints[route_order[r->next_wp]].name,
               pose->seq, cross_track);
        ++r->next_wp;
    }

    bool at_end = idx >= ap->count - 1 && cross_track < ROUTE_LOST_DISTANCE_MM;
    float to_center = dist_to(pose, GRAY_CENTER_X_MM, GRAY_CENTER_Y_MM);
    if (r->phase == PHASE_CENTER && (to_center < CENTER_CAPTURE_MM || at_end)) {
        drive_stop(&r->drive);
        r->begin_sound = true;
        r->last_stop_reason = "at gray centre";
        printf("At the gray field centre (%.0f mm off). Starting sound mode.\n", to_center);
        return;
    }
    if (at_end) {
        drive_stop(&r->drive);
        r->last_stop_reason = "lap complete";
        printf("One lap complete at P14. Heading to the gray field centre.\n");
        r->transfer_request = true;
        return;
    }
    if (cross_track > ROUTE_LOST_DISTANCE_MM) {
        r->state = DONE;
        drive_stop(&r->drive);
        r->last_stop_reason = "too far from path";
        printf("Robot is %.0f mm from the path (limit %u): stopped. Press B to restart.\n",
               cross_track, ROUTE_LOST_DISTANCE_MM);
        return;
    }

    /* Pure pursuit: aim at a point a lookahead distance ahead on the path; the circle through
     * the robot and that point gives the curvature to command. */
    float v = ap->pts[idx].speed;
    float kk = (r->phase == PHASE_LAP) ? r->lap_k : 1.0f;
    float ratio = (v - ROUTE_MIN_SPEED * kk) / ((ROUTE_SPEED_REF - ROUTE_MIN_SPEED) * kk);
    if (ratio < 0.0f) ratio = 0.0f;
    if (ratio > 1.0f) ratio = 1.0f;
    /* Curve lookahead stays at its minimum whatever the speed (a longer one cuts the U-turns: it must stay below
     * the turn radius); only the straight-line lookahead grows with the lap speed. */
    float lookahead = ROUTE_LOOKAHEAD_MIN_MM + ratio * kk * (ROUTE_LOOKAHEAD_MAX_MM - ROUTE_LOOKAHEAD_MIN_MM);
    int look = path_lookahead_index(ap, idx, lookahead);
    float dx = ap->pts[look].x - pose->x_mm, dy = ap->pts[look].y - pose->y_mm;
    int32_t alpha = wrap_ddeg((int32_t)lroundf(atan2f(dy, dx) * (1800.0f / PI_F)) - pose->angle_ddeg);

    if (abs(alpha) > ROUTE_PIVOT_ENTER_DDEG) r->pivoting = true;
    else if (abs(alpha) <= ROUTE_PIVOT_EXIT_DDEG) r->pivoting = false;

    float curvature = 0.0f;
    if (r->pivoting) {
        drive_pivot(&r->drive, alpha > 0 ? -ROUTE_PIVOT_SPEED : ROUTE_PIVOT_SPEED,
                    alpha > 0 ? ROUTE_PIVOT_SPEED : -ROUTE_PIVOT_SPEED);
    } else {
        /* Near the end the lookahead point gets very close and k would explode: use at least the
         * minimum lookahead, then cap k. */
        float dist = hypotf(dx, dy), min_look = ROUTE_LOOKAHEAD_MIN_MM;
        curvature = 2.0f * sinf(alpha * DDEG_TO_RAD) / (dist > min_look ? dist : min_look);
        if (curvature > ROUTE_MAX_CURVATURE) curvature = ROUTE_MAX_CURVATURE;
        if (curvature < -ROUTE_MAX_CURVATURE) curvature = -ROUTE_MAX_CURVATURE;
        float half = ROUTE_TRACK_WIDTH_MM * 0.5f;
        float wl = v * (1.0f - curvature * half), wr = v * (1.0f + curvature * half); /* + = left turn */
        /* If the outer wheel would exceed the limit, scale BOTH wheels so the curvature is kept. */
        float peak = fmaxf(fabsf(wl), fabsf(wr)), limit = ROUTE_MAX_SPEED - ROUTE_ENCODER_MAX_TRIM;
        if (peak > limit) { wl *= limit / peak; wr *= limit / peak; }
        drive_command(&r->drive, (int32_t)lroundf(wl), (int32_t)lroundf(wr));
    }

    if (r->phase == PHASE_LAP) {
        runlog_sample_t s = {
            .t_ms = to_ms_since_boot(r->now), .x_mm = pose->x_mm, .y_mm = pose->y_mm,
            .angle_ddeg = pose->angle_ddeg, .seq = pose->seq, .pivoting = r->pivoting,
            .path_idx = (uint16_t)idx, .xte_mm = signed_xte, .alpha_ddeg = (int16_t)alpha,
            .curvature = curvature, .speed = (int16_t)lroundf(v),
            .cmd_left = (int16_t)r->drive.cmd_l, .cmd_right = (int16_t)r->drive.cmd_r,
            .enc_left = (int16_t)win_l, .enc_right = (int16_t)win_r,
            .trim_left = (int16_t)r->drive.trim_l, .trim_right = (int16_t)r->drive.trim_r,
        };
        runlog_add(&r->runlog, &s);
    }
    if (absolute_time_diff_us(r->last_report, r->now) >= 200000) {
        r->last_report = r->now;
        printf("%s %s next=%s seq=%u x=%d y=%d s=%.0f/%.0f xte=%.0f alpha=%.1f k=%.4f v=%.0f enc=%ld,%ld trim=%ld,%ld cmd=%ld,%ld\n",
               state_name(r->state), r->pivoting ? "PIVOT" : "ARC",
               r->next_wp < ROUTE_ORDER_COUNT ? route_waypoints[route_order[r->next_wp]].name : "-",
               pose->seq, pose->x_mm, pose->y_mm, ap->pts[idx].s, ap->length, cross_track, alpha / 10.0f,
               curvature, v, (long)win_l, (long)win_r, (long)r->drive.trim_l, (long)r->drive.trim_r,
               (long)r->drive.cmd_l, (long)r->drive.cmd_r);
    }
}

void lap_step(robot_t *r)
{
    if (r->state != RUNNING && r->state != PAUSED_DATA_LOSS) return;
    if (!r->pose_fresh) {                  /* R8: stop when the position is lost */
        if (r->state != PAUSED_DATA_LOSS) {
            printf("Pose/sequence stale; stopping motors.\n");
            r->paused_from = r->state;
        }
        r->state = PAUSED_DATA_LOSS;
        drive_reset(&r->drive, r->now);
        return;
    }
    if (r->state == PAUSED_DATA_LOSS) {
        r->state = r->paused_from;
        printf("Fresh pose sequence restored; resuming %s.\n", state_name(r->state));
    }
    if (r->new_pose_sample) follow_sample(r);
}

void transfer_step(robot_t *r)
{
    if (!r->transfer_request) return;
    r->transfer_request = false;
    if (!r->encoders_ready || !r->pose_fresh) {
        printf("Transfer refused: needs encoders ok and a fresh pose.\n");
        if (r->state == RUNNING) r->state = DONE;
        return;
    }
    float cx = GRAY_CENTER_X_MM, cy = GRAY_CENTER_Y_MM;
    float xy[2][2] = { { (float)r->pose.x_mm, (float)r->pose.y_mm }, { cx, cy } };
    if (hypotf(xy[0][0] - cx, xy[0][1] - cy) < CENTER_CAPTURE_MM) {
        printf("Already at the gray centre.\n");
        r->begin_sound = true;
        return;
    }
    path_params_t cp = {
        .spacing_mm = ROUTE_PATH_SPACING_MM, .corner_radius_mm = ROUTE_CORNER_RADIUS_MM,
        .cruise_speed = CENTER_CRUISE_SPEED, .min_speed = CENTER_MIN_SPEED,
        .slow_radius_mm = ROUTE_SLOW_RADIUS_MM, .decel_per_mm = ROUTE_DECEL_PER_MM,
        .accel_per_mm = ROUTE_ACCEL_PER_MM, .end_speed = CENTER_END_SPEED,
    };
    if (!path_build(&r->center_path, (const float (*)[2])xy, 2, false, 0, &cp)) {
        printf("Could not build the path to the centre.\n");
        r->state = DONE;
        return;
    }
    r->phase = PHASE_CENTER;
    r->ap = &r->center_path;
    r->path_idx = 0;
    r->pivoting = false;
    drive_reset(&r->drive, r->now);
    r->state = RUNNING;
    printf("Path to the gray centre (%.0f,%.0f): %.0f mm. Turning toward it, then driving.\n", cx, cy, r->center_path.length);
}
