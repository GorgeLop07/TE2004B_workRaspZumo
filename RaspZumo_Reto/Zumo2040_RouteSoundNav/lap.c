#include "robot.h"
#include <stdio.h>
#include "monitor.h"
#include <stdlib.h>
#include "motors.h"
#include "beep.h"
#include "survey_route.h"
#include "flightlog.h"

const pose_est_params_t lap_est_params = {
    .mm_per_tick = ROUTE_EST_MM_PER_TICK, .track_drive_mm = ROUTE_EST_TRACK_MM,
    .track_pivot_mm = ODOM_PIVOT_TRACK_MM, .gain_xy = ROUTE_EST_GAIN_XY, .gain_th = ROUTE_EST_GAIN_TH,
    .jump_mm = ROUTE_EST_JUMP_MM,
};

/* Path speed profile for a chosen lap cruise speed. Min speed, braking/acceleration per mm and the
 * straight-line pure-pursuit lookahead all scale with cruise/ROUTE_SPEED_REF. */
static path_params_t lap_params(int cruise, int slow_r, float ramp_k)
{
    float k = (float)cruise / ROUTE_SPEED_REF;
    path_params_t p = {
        .spacing_mm = ROUTE_PATH_SPACING_MM, .corner_radius_mm = ROUTE_CORNER_RADIUS_MM,
        .cruise_speed = (float)cruise, .min_speed = ROUTE_MIN_SPEED * k,
        .slow_radius_mm = (float)slow_r, .decel_per_mm = ROUTE_DECEL_PER_MM * k * ramp_k,
        .accel_per_mm = ROUTE_ACCEL_PER_MM * k * ramp_k, .end_speed = ROUTE_END_SPEED,
    };
    return p;
}

static bool build_lap(robot_t *r)
{
    path_params_t pp = lap_params(r->lap_cruise, r->lap_slow_r, r->ramp_k);
    bool ok = SURVEY_ROUTE_COUNT > 0
        ? path_build_dense(&r->path, survey_route, SURVEY_ROUTE_COUNT, &pp)       /* measured on the line */
        : path_build(&r->path, (const float (*)[2])r->route_xy, ROUTE_ORDER_COUNT, true, route_segment_type, &pp);
    if (!ok) return false;
    int from = 0;
    for (int i = 0; i < ROUTE_ORDER_COUNT; ++i) {
        /* P14 is both ends of the closed lap: the start is index 0, not the closest point (the end) */
        from = i == 0 ? 0 : path_closest(&r->path, r->route_xy[i][0], r->route_xy[i][1], from, r->path.count);
        if (i == ROUTE_ORDER_COUNT - 1) from = r->path.count - 1;
        r->wp_path_idx[i] = from;
    }
    return true;
}

const char *lap_path_kind(void)
{
    return SURVEY_ROUTE_COUNT > 0 ? "surveyed on the line" : "geometric, from 14 waypoints";
}

bool lap_init(robot_t *r)
{
    for (int i = 0; i < ROUTE_ORDER_COUNT; ++i) {
        r->route_xy[i][0] = route_waypoints[route_order[i]].x_mm;
        r->route_xy[i][1] = route_waypoints[route_order[i]].y_mm;
    }
    r->lap_cruise = ROUTE_CRUISE_SPEED;
    r->lap_slow_r = ROUTE_SLOW_RADIUS_MM;
    r->turn_gain_left = ROUTE_TURN_GAIN_LEFT;
    r->turn_gain_right = ROUTE_TURN_GAIN_RIGHT;
    r->look_max = ROUTE_LOOKAHEAD_MAX_MM;
    r->ramp_k = 1.0f;
    r->lap_k = 1.0f;
    r->ap = &r->path;
    r->phase = PHASE_LAP;
    return build_lap(r);
}

void lap_request_start(robot_t *r)
{
    /* The start is the first point of the path: P14 as surveyed on the line, or P14 from route_config. */
    float x0 = r->path.pts[0].x, y0 = r->path.pts[0].y;
    float d = r->have_pose ? dist_to(&r->pose, x0, y0) : -1.0f;
    log_printf("Start requested: encoders=%s pose_fresh=%d status=0x%02X dist_to_start=%.0f mm (limit %u)\n",
           r->encoders_ready ? "ok" : "FAIL", r->pose_fresh, r->pose.status, d, ROUTE_START_RADIUS_MM);
    /* Refusals beep (two low beeps): without the USB cable this is the only feedback. */
    if (!r->encoders_ready) { beep(BEEP_REFUSED); log_printf("Start refused: wheel encoder initialization failed.\n"); return; }
    if (!r->pose_fresh) { beep(BEEP_REFUSED); log_printf("Start refused: waiting for valid, fresh CAN pose sequence.\n"); return; }
    if (d > ROUTE_START_RADIUS_MM) { beep(BEEP_REFUSED); log_printf("Start refused: %.0f mm from the start (%.0f, %.0f), limit %u mm.\n", d, x0, y0, ROUTE_START_RADIUS_MM); return; }

    r->lap_k = (float)r->lap_cruise / ROUTE_SPEED_REF;
    if (!build_lap(r)) { beep(BEEP_REFUSED); log_printf("Path rebuild failed.\n"); return; }
    beep(BEEP_START);
    blind_set(r, false, false, false);   /* the lap and the trip to the centre use the camera */
    flight_reset();                      /* the recorder keeps this run */
    r->phase = PHASE_LAP;
    r->ap = &r->path;
    r->path_idx = 0;
    r->next_wp = 1;
    r->pivoting = false;
    runlog_reset(&r->runlog);
    r->log_enc_l = r->log_enc_r = 0;
    r->last_log_ms = 0;
    r->lap_start_ms = to_ms_since_boot(r->now);
    drive_reset(&r->drive, r->now);
    if (!r->est.valid)   /* normally already running (and averaging the camera) while parked */
        pose_est_reset(&r->est, to_ms_since_boot(r->now), r->pose.x_mm, r->pose.y_mm, r->pose.angle_ddeg * DDEG_TO_RAD);
    r->state = RUNNING;
    log_printf("Route start accepted (cruise %d PWM, curves slow below R=%d mm, ramps x%.2f, turn gain L %.2f R %.2f, lookahead max %d, path %.0f mm). Heading=%.1f deg.\n",
           r->lap_cruise, r->lap_slow_r, (double)r->ramp_k, (double)r->turn_gain_left, (double)r->turn_gain_right, r->look_max, r->path.length, r->pose.angle_ddeg / 10.0f);
}

/* One control step, run every loop (10 ms) on the estimated pose: progress along the path, stop
 * conditions and pure pursuit -> wheel commands. */
static void follow_step(robot_t *r)
{
    const path_t *ap = r->ap;
    const lp_data_t *pose = &r->pose;
    uint32_t now_ms = to_ms_since_boot(r->now);
    if (absolute_time_diff_us(r->drive.last_fb, r->now) >= ROUTE_WHEEL_PERIOD_MS * 1000)
        drive_feedback(&r->drive, r->now, 0, 0);
    float px, py, pth;
    pose_est_get(&r->est, &px, &py, &pth);

    r->path_idx = path_closest(ap, px, py, r->path_idx, ROUTE_SEARCH_WINDOW_PTS);
    int idx = r->path_idx;
    int next_i = idx < ap->count - 1 ? idx + 1 : idx;
    int prev_i = idx < ap->count - 1 ? idx : idx - 1;
    float tx = ap->pts[next_i].x - ap->pts[prev_i].x, ty = ap->pts[next_i].y - ap->pts[prev_i].y;
    float tlen = hypotf(tx, ty);
    float signed_xte = tlen > 1e-3f ?   /* + = robot to the left of the path direction */
        (tx * (py - ap->pts[idx].y) - ty * (px - ap->pts[idx].x)) / tlen : 0.0f;
    float cross_track = hypotf(px - ap->pts[idx].x, py - ap->pts[idx].y);

    while (r->phase == PHASE_LAP && r->next_wp < ROUTE_ORDER_COUNT && idx >= r->wp_path_idx[r->next_wp]) {
        log_printf("Passed %s at %.2f s (off path %.0f mm).\n", route_waypoints[route_order[r->next_wp]].name,
               (now_ms - r->lap_start_ms) / 1000.0f, cross_track);
        ++r->next_wp;
    }

    bool at_end = idx >= ap->count - 1 && cross_track < ROUTE_LOST_DISTANCE_MM;
    if (at_end) {
        drive_stop(&r->drive);
        r->last_stop_reason = "lap complete";
        log_printf("One lap complete at P14 in %.2f s. Heading to the gray field centre.\n", (now_ms - r->lap_start_ms) / 1000.0f);
        r->transfer_request = true;
        return;
    }
    if (cross_track > ROUTE_LOST_DISTANCE_MM) {
        r->state = DONE;
        drive_stop(&r->drive);
        r->last_stop_reason = "too far from path";
        log_printf("Robot is %.0f mm from the path (limit %u): stopped. Press B to restart.\n",
               cross_track, ROUTE_LOST_DISTANCE_MM);
        return;
    }

    /* Pure pursuit: aim at a point a lookahead distance ahead on the path; the circle through
     * the robot and that point gives the curvature to command. */
    float v = ap->pts[idx].speed;
    float kk = r->lap_k;
    float ratio = (v - ROUTE_MIN_SPEED * kk) / ((ROUTE_SPEED_REF - ROUTE_MIN_SPEED) * kk);
    if (ratio < 0.0f) ratio = 0.0f;
    if (ratio > 1.0f) ratio = 1.0f;
    /* Curve lookahead stays at its minimum whatever the speed (a longer one cuts the U-turns: it must stay below
     * the turn radius); only the straight-line lookahead grows with the lap speed. */
    float lookahead = ROUTE_LOOKAHEAD_MIN_MM + ratio * kk * (r->look_max - ROUTE_LOOKAHEAD_MIN_MM);
    int look = path_lookahead_index(ap, idx, lookahead);
    float dx = ap->pts[look].x - px, dy = ap->pts[look].y - py;
    int32_t alpha = (int32_t)lroundf(wrap_rad(atan2f(dy, dx) - pth) * (1800.0f / PI_F));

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
        /* Gain per turn direction: the motors differ (left ~7% weaker) and the tracks slip, so left turns
         * over-turn and right turns under-turn with the plain kinematic split. */
        float half = ROUTE_TRACK_WIDTH_MM * 0.5f * (curvature > 0.0f ? r->turn_gain_left : r->turn_gain_right);
        float wl = v * (1.0f - curvature * half), wr = v * (1.0f + curvature * half); /* + = left turn */
        /* If the outer wheel would exceed the limit, scale BOTH wheels so the curvature is kept. */
        float peak = fmaxf(fabsf(wl), fabsf(wr)), limit = ROUTE_MAX_SPEED - ROUTE_ENCODER_MAX_TRIM;
        if (peak > limit) { wl *= limit / peak; wr *= limit / peak; }
        drive_command(&r->drive, (int32_t)lroundf(wl), (int32_t)lroundf(wr));
    }

    /* Log a row every ROUTE_LOG_PERIOD_MS and on every camera sample (cam = 1: x, y, angle are new). */
    bool cam_row = r->new_pose_sample && r->last_cam_ms == to_ms_since_boot(r->last_can_rx);
    if (r->phase == PHASE_LAP && (cam_row || now_ms - r->last_log_ms >= ROUTE_LOG_PERIOD_MS)) {
        r->last_log_ms = now_ms;
        runlog_sample_t s = {
            .t_ms = now_ms, .x_mm = pose->x_mm, .y_mm = pose->y_mm,
            .angle_ddeg = pose->angle_ddeg, .seq = pose->seq, .pivoting = r->pivoting,
            .path_idx = (uint16_t)idx, .xte_mm = signed_xte, .alpha_ddeg = (int16_t)alpha,
            .curvature = curvature, .speed = (int16_t)lroundf(v),
            .cmd_left = (int16_t)r->drive.cmd_l, .cmd_right = (int16_t)r->drive.cmd_r,
            .enc_left = (int16_t)r->log_enc_l, .enc_right = (int16_t)r->log_enc_r,
            .trim_left = (int16_t)r->drive.trim_l, .trim_right = (int16_t)r->drive.trim_r,
            .est_x_mm = (int16_t)lroundf(px), .est_y_mm = (int16_t)lroundf(py),
            .est_angle_ddeg = (int16_t)lroundf(pth * (1800.0f / PI_F)), .cam = cam_row,
            .age_ms = (uint16_t)(cam_row ? r->last_age_ms : 0),
            .cam_err_mm = (int16_t)lroundf(cam_row ? r->est.last_err_mm : 0.0f),
        };
        runlog_add(&r->runlog, &s);
        r->log_enc_l = r->log_enc_r = 0;
    }
    if (absolute_time_diff_us(r->last_report, r->now) >= 200000) {
        r->last_report = r->now;
        log_printf("%s %s next=%s seq=%u age=%dms est=(%.0f,%.0f) cam=(%d,%d) s=%.0f/%.0f xte=%.0f alpha=%.1f k=%.4f v=%.0f trim=%ld,%ld cmd=%ld,%ld\n",
               state_name(r->state), r->pivoting ? "PIVOT" : "ARC",
               r->next_wp < ROUTE_ORDER_COUNT ? route_waypoints[route_order[r->next_wp]].name : "-",
               pose->seq, r->last_age_ms, px, py, pose->x_mm, pose->y_mm, ap->pts[idx].s, ap->length, cross_track,
               alpha / 10.0f, curvature, v, (long)r->drive.trim_l, (long)r->drive.trim_r,
               (long)r->drive.cmd_l, (long)r->drive.cmd_r);
    }
}

static void center_step(robot_t *r);

void lap_step(robot_t *r)
{
    if (r->state != RUNNING && r->state != PAUSED_DATA_LOSS) return;
    /* R8: stop when the position is lost. The encoders carry the pose between camera samples, so only a
     * camera silence longer than ROUTE_DEAD_RECKON_MS (or no estimate at all) stops the robot. */
    /* signed: last_cam_ms is stamped after r->now in the same loop, so it can be 1 ms ahead */
    int32_t since_cam = (int32_t)(to_ms_since_boot(r->now) - r->last_cam_ms);
    bool pose_ok = r->est.valid && r->encoders_ready && since_cam < ROUTE_DEAD_RECKON_MS;
    if (!pose_ok) {
        if (r->state != PAUSED_DATA_LOSS) {
            log_printf("No camera sample for %ld ms; stopping motors.\n", (long)since_cam);
            r->paused_from = r->state;
        }
        r->state = PAUSED_DATA_LOSS;
        drive_reset(&r->drive, r->now);
        return;
    }
    if (r->state == PAUSED_DATA_LOSS) {
        r->state = r->paused_from;
        log_printf("Camera samples restored; resuming %s.\n", state_name(r->state));
    }
    if (r->phase == PHASE_CENTER) center_step(r);
    else follow_step(r);
}

bool goto_tick(robot_t *r, float cruise, float capture_mm, const char *label, goto_out_t *out)
{
    if (absolute_time_diff_us(r->drive.last_fb, r->now) >= ROUTE_WHEEL_PERIOD_MS * 1000)
        drive_feedback(&r->drive, r->now, 0, 0);
    float x, y, th;
    robot_pose(r, &x, &y, &th);
    goto_params_t p = {
        .cruise = cruise, .min_speed = CENTER_MIN_SPEED, .slow_mm = GOTO_SLOW_MM, .capture_mm = capture_mm,
        .pivot_speed = GOTO_PIVOT_SPEED, .align_enter_deg = GOTO_ALIGN_ENTER_DEG,
        .align_exit_deg = GOTO_ALIGN_EXIT_DEG, .look_min_mm = ROUTE_LOOKAHEAD_MIN_MM,
        .max_curvature = ROUTE_MAX_CURVATURE, .track_mm = ROUTE_TRACK_WIDTH_MM,
        .turn_gain_left = r->turn_gain_left, .turn_gain_right = r->turn_gain_right,
    };
    goto_step(&p, &r->nav, x, y, th, out);
    /* Pivot boost: on the gray sheet (and with tired batteries) GOTO_PIVOT_SPEED sometimes stops turning
     * for seconds. Every GOTO_BOOST_CHECK_MS that turned less than 2 deg, add GOTO_BOOST_STEP PWM. */
    uint32_t now_ms = to_ms_since_boot(r->now);
    if (!out->pivot) {
        r->pivot_boost = 0;
        r->pivot_ref_ms = 0;
    } else if (r->pivot_ref_ms == 0) {
        r->pivot_ref_ms = now_ms;
        r->pivot_ref_th = th;
    } else if (now_ms - r->pivot_ref_ms >= GOTO_BOOST_CHECK_MS) {
        if (fabsf(wrap_rad(th - r->pivot_ref_th)) < 2.0f * (PI_F / 180.0f) &&
            GOTO_PIVOT_SPEED + r->pivot_boost < GOTO_PIVOT_MAX)
            r->pivot_boost += GOTO_BOOST_STEP;
        r->pivot_ref_ms = now_ms;
        r->pivot_ref_th = th;
    }
    if (out->pivot && r->pivot_boost) {
        int sgn = out->right > 0 ? 1 : -1;
        out->left = -sgn * (GOTO_PIVOT_SPEED + r->pivot_boost);
        out->right = sgn * (GOTO_PIVOT_SPEED + r->pivot_boost);
    }
    if (out->arrived) drive_stop(&r->drive);
    else if (out->pivot) drive_pivot(&r->drive, out->left, out->right);
    else drive_command(&r->drive, out->left, out->right);
    if (absolute_time_diff_us(r->last_report, r->now) >= 200000) {
        r->last_report = r->now;
        log_printf("GOTO %s %s %s=(%.0f,%.0f,%.0f deg) cam=(%d,%d)%s target=(%.0f,%.0f) d=%.0f err=%.0f cmd=%ld,%ld\n",
                   label, out->pivot ? "PIVOT" : "ARC", r->blind ? "blind" : "est", x, y, th * (180.0f / PI_F),
                   r->pose.x_mm, r->pose.y_mm, r->blind ? " (not used)" : "",
                   r->nav.tx, r->nav.ty, out->dist_mm, out->err_deg, (long)r->drive.cmd_l, (long)r->drive.cmd_r);
    }
    return out->arrived;
}

/* After the lap: drive to the gray-field centre, then sound mode. */
static void center_step(robot_t *r)
{
    goto_out_t o;
    if (!goto_tick(r, CENTER_CRUISE_SPEED, CENTER_CAPTURE_MM, "to-centre", &o)) return;
    r->begin_sound = true;
    r->last_stop_reason = "at gray centre";
    log_printf("At the gray field centre (%.0f mm off). Starting sound mode.\n", o.dist_mm);
}

void transfer_step(robot_t *r)
{
    if (!r->transfer_request) return;
    r->transfer_request = false;
    if (!r->encoders_ready || !r->est.valid) {
        log_printf("Transfer refused: needs encoders ok and a pose estimate (camera seen at least once).\n");
        if (r->state == RUNNING) r->state = DONE;
        return;
    }
    blind_set(r, false, false, false);   /* the trip to the centre uses the camera; blind starts there */
    float x, y, th;
    pose_est_get(&r->est, &x, &y, &th);
    float cx = r->gray_target[0][0], cy = r->gray_target[0][1];
    float d = hypotf(x - cx, y - cy);
    if (d < CENTER_CAPTURE_MM) {
        log_printf("Already at the gray centre.\n");
        r->begin_sound = true;
        return;
    }
    goto_start(&r->nav, cx, cy);
    r->nav_field = 0;
    r->phase = PHASE_CENTER;
    r->pivoting = false;
    drive_reset(&r->drive, r->now);
    r->state = RUNNING;
    log_printf("Going to the gray centre (%.0f,%.0f): %.0f mm from (%.0f,%.0f). Turning toward it, then driving.\n",
               cx, cy, d, x, y);
}
