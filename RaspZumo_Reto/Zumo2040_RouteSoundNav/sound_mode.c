/* Sound mode, after the lap, at the centre of the gray field. Two ways to use the tone:
 *  - GRAY_NAV_GOTO 1 (default): the tone selects a point of the gray field (1000 Hz -> white target,
 *    1300 Hz -> black target) and the robot drives there on the pose estimate (encoders + camera, like
 *    the lap). At the point it averages the five sensors and compares them with the reading recorded
 *    there, so both the positioning and the reflectance take part in the result.
 *  - GRAY_NAV_GOTO 0: (1) 360 deg turn in place to calibrate the five sensors, then (2) steer with the
 *    reflectance gradient toward the white or black side. Pose from the wheel encoders; the camera
 *    only corrects it when it is visible.
 * The five sensors are read by core 1 (sampler.c). */
#include "robot.h"
#include <stdio.h>
#include "monitor.h"
#include "sampler.h"
#include "beep.h"
#include "FreeRTOS.h"
#include "task.h"

static const float gray_lat_mm[GRAY_SENSOR_COUNT] = GRAY_SENSOR_LAT_MM;
static const char *const target_name[3] = { "CENTRE", "WHITE", "BLACK" };

void sound_init(robot_t *r)
{
    odom_set(&r->odom, 0.0f, 0.0f, 0.0f);
    r->track_drive_mm = ROUTE_TRACK_WIDTH_MM;
    r->track_pivot_mm = ODOM_PIVOT_TRACK_MM;
    soundnav_reset(&r->sound_state);
    grad_reset(&r->gray_window, SOUND_FIT_WINDOW);
    r->sound_phase = SND_LISTEN;
    const float t[3][3] = { { GRAY_CENTER_X_MM, GRAY_CENTER_Y_MM, 0 },
                            { GRAY_WHITE_X_MM, GRAY_WHITE_Y_MM, GRAY_WHITE_REF_US },
                            { GRAY_BLACK_X_MM, GRAY_BLACK_Y_MM, GRAY_BLACK_REF_US } };
    for (int i = 0; i < 3; ++i) {
        r->gray_target[i][0] = t[i][0];
        r->gray_target[i][1] = t[i][1];
        r->gray_ref_us[i] = t[i][2];
    }
}

/* Mean of the five sensors of one sample, us (larger = darker). */
static float gray_mean_us(const gray_sample_t *g)
{
    float m = 0.0f;
    for (int j = 0; j < GRAY_SENSOR_COUNT; ++j) m += (float)g->us[j];
    return m / GRAY_SENSOR_COUNT;
}

/* Keys 0 / 1 / 2: the current camera pose (robot standing still on the spot) becomes the centre /
 * white / black target, with the reading there as its reference. */
void sound_record_target(robot_t *r, int which)
{
    if (!r->pose_fresh) { printf("Target not recorded: no fresh camera pose.\n"); return; }
    gray_sample_t g;
    float ref = sampler_latest(&g) ? gray_mean_us(&g) : 0.0f;
    r->gray_target[which][0] = r->pose.x_mm;
    r->gray_target[which][1] = r->pose.y_mm;
    r->gray_ref_us[which] = ref;
    static const char *const def[3] = { "CENTER", "WHITE", "BLACK" };
    printf("%s target = camera (%d, %d) mm, gray %.0f us (S1..S5 %u %u %u %u %u). Until reset; to keep it, in route_config.h:\n"
           "#define GRAY_%s_X_MM %d\n#define GRAY_%s_Y_MM %d\n",
           target_name[which], r->pose.x_mm, r->pose.y_mm, (double)ref, (unsigned)g.us[0], (unsigned)g.us[1],
           (unsigned)g.us[2], (unsigned)g.us[3], (unsigned)g.us[4], def[which], r->pose.x_mm, def[which], r->pose.y_mm);
    if (which) printf("#define GRAY_%s_REF_US %.0f\n", def[which], (double)ref);
}

void sound_begin(robot_t *r)
{
    drive_reset(&r->drive, r->now);
    r->nav.active = false;
    r->nav_field = 0;
    r->measuring = r->nav_paused = false;
    r->tone_new = false;                   /* a tone heard during the lap or the trip is not a command */
    if (GRAY_NAV_GOTO && !r->spin_request) {
        r->state = SOUND;
        r->sound_phase = SND_LISTEN;
        if (GRAY_AUTO_BLIND) blind_set(r, true, GRAY_AUTO_BLIND == 2, true);   /* lap -> centre -> blind by itself */
        log_printf("SOUND mode: waiting for a tone. 1000 Hz -> WHITE (%.0f,%.0f), 1300 Hz -> BLACK (%.0f,%.0f). Keys W / K simulate them.\n",
                   r->gray_target[1][0], r->gray_target[1][1], r->gray_target[2][0], r->gray_target[2][1]);
        return;
    }
    r->spin_request = false;
    if (r->pose_fresh) odom_set(&r->odom, r->pose.x_mm, r->pose.y_mm, r->pose.angle_ddeg * DDEG_TO_RAD);
    spinscan_reset(&r->scan);
    grad_reset(&r->gray_window, SOUND_FIT_WINDOW);
    soundnav_reset(&r->sound_state);
    r->audio_dir = 0;
    r->sound_phase = SND_SPIN;
    r->spin_start_ms = to_ms_since_boot(r->now);
    r->spin_theta0 = r->odom.theta_rad;
    r->spin_last_theta = r->odom.theta_rad - 10.0f;   /* forces a sample at once */
    r->cam_total = 0.0f;
    r->cam_samples = 0;
    r->cam_have_last = r->pose_fresh;
    r->cam_last = r->pose.angle_ddeg * DDEG_TO_RAD;
    r->state = SOUND;
    log_printf("SOUND mode (encoders + gray sensors, camera optional): calibration turn, 360 deg in place...\n");
}

/* The camera, when visible, measures the real rotation during the turn and afterwards nudges the
 * dead-reckoned pose (low gain: its data is ~150 ms old). */
static void use_camera(robot_t *r)
{
    float cam_th = r->pose.angle_ddeg * DDEG_TO_RAD;
    if (r->sound_phase == SND_SPIN) {
        if (r->cam_have_last) { r->cam_total += wrap_rad(cam_th - r->cam_last); ++r->cam_samples; }
        r->cam_last = cam_th;
        r->cam_have_last = true;
        return;
    }
    odom_t *o = &r->odom;
    float jump = hypotf(r->pose.x_mm - o->x_mm, r->pose.y_mm - o->y_mm);
    float gain = jump > 100.0f ? 1.0f : 0.1f;
    o->x_mm += gain * (r->pose.x_mm - o->x_mm);
    o->y_mm += gain * (r->pose.y_mm - o->y_mm);
    if (!r->sound_state.pivoting) o->theta_rad += gain * wrap_rad(cam_th - o->theta_rad);
    if (jump > 100.0f) grad_reset(&r->gray_window, SOUND_FIT_WINDOW);
}

static void spin_step(robot_t *r, uint32_t now_ms)
{
    odom_t *o = &r->odom;
    drive_pivot(&r->drive, -SOUND_SPIN_PWM, SOUND_SPIN_PWM);
    /* Sample by ANGLE, not by time (the robot may turn slowly). */
    gray_sample_t g;
    if (fabsf(o->theta_rad - r->spin_last_theta) >= SOUND_SPIN_STEP_DEG * (PI_F / 180.0f) &&
        sampler_latest(&g) && g.seq != r->gray_seq_used) {
        r->gray_seq_used = g.seq;
        r->spin_last_theta = o->theta_rad;
        float v[GRAY_SENSOR_COUNT];
        for (int j = 0; j < GRAY_SENSOR_COUNT; ++j) v[j] = (float)g.us[j];
        spinscan_add(&r->scan, o->theta_rad, v);
    }
    float rot = spinscan_rotation_rad(&r->scan);
    /* The wheels slip when turning in place (encoders over-count): with the camera visible, finish
     * on the REAL rotation. */
    bool have_cam = r->cam_samples >= 6;
    bool done = have_cam ? fabsf(r->cam_total) >= 2.0f * PI_F - 0.05f : rot >= 2.0f * PI_F;
    if (!(done || rot >= 2.0f * PI_F * 2.2f || now_ms - r->spin_start_ms > SOUND_SPIN_TIMEOUT_MS)) return;

    drive_reset(&r->drive, r->now);
    float scale = 1.0f;
    bool cam_ok = false;
    if (r->cam_samples >= 12 && rot > 1.0f) {
        float k = fabsf(r->cam_total) / rot;
        if (k > 0.3f && k < 1.7f) { scale = k; cam_ok = true; }
    }
    float offs[GRAY_SENSOR_COUNT], sgx = 0, sgy = 0, snr = 0;
    if (!spinscan_solve(&r->scan, GRAY_SENSOR_FORWARD_MM, gray_lat_mm, scale, offs, &sgx, &sgy, &snr)) {
        log_printf("Calibration turn FAILED (rotated %.0f deg, %d samples). Press Z to repeat.\n", rot * 180.0f / PI_F, r->scan.n);
        for (int j = 0; j < GRAY_SENSOR_COUNT; ++j) r->gray_off[j] = 0.0f;
    } else {
        for (int j = 0; j < GRAY_SENSOR_COUNT; ++j) r->gray_off[j] = offs[j];
        log_printf("Calibration turn: %.0f deg by encoders%s; sensor offsets S1..S5 = %.0f %.0f %.0f %.0f %.0f us\n",
               rot * 180.0f / PI_F, cam_ok ? "" : " (camera not available)", offs[0], offs[1], offs[2], offs[3], offs[4]);
        if (snr >= SOUND_SPIN_MIN_SNR) {
            r->sound_state.last_gx = sgx;
            r->sound_state.last_gy = sgy;
            r->sound_state.have_grad = true;
            log_printf("  gradient |g|=%.2f us/mm, darker toward %.0f deg (0=+X, CCW), snr=%.1f. Waiting for a tone.\n",
                   hypotf(sgx, sgy), atan2f(sgy, sgx) * 180.0f / PI_F, snr);
        } else {
            log_printf("  gradient too weak in this turn (snr=%.1f): it will be found while moving. Waiting for a tone.\n", snr);
        }
    }
    if (cam_ok) {
        r->track_pivot_mm /= scale;   /* the camera saw `scale` x the rotation the encoders reported */
        o->theta_rad = r->spin_theta0 + (o->theta_rad - r->spin_theta0) * scale;
        log_printf("  odometry heading corrected with the camera: scale %.3f, effective pivot track %.1f mm\n", scale, r->track_pivot_mm);
    }
    grad_reset(&r->gray_window, SOUND_FIT_WINDOW);
    r->next_ctl_ms = now_ms + 500;   /* let the robot settle before moving */
    r->sound_phase = SND_LISTEN;
}

static void listen_step(robot_t *r, uint32_t now_ms)
{
    gray_sample_t g;
    if (!sampler_latest(&g)) return;
    r->next_ctl_ms = now_ms + SOUND_PERIOD_MS;
    drive_feedback(&r->drive, r->now, 0, 0);

    odom_t *o = &r->odom;
    float mean = 0.0f;                       /* offset-corrected reading, us (longer = darker) */
    for (int j = 0; j < GRAY_SENSOR_COUNT; ++j) {
        float t_us = (float)g.us[j] - r->gray_off[j];
        if (t_us < 5.0f) t_us = 5.0f;
        mean += t_us;
        /* The reading is a discharge TIME: near white it barely changes while the surface changes a
         * lot, so the plane fit uses the reflectance index 1000/t. Darkness = -index. */
        float lat = gray_lat_mm[j];                            /* S1 is the leftmost */
        grad_add(&r->gray_window,
                 o->x_mm + GRAY_SENSOR_FORWARD_MM * cosf(o->theta_rad) - lat * sinf(o->theta_rad),
                 o->y_mm + GRAY_SENSOR_FORWARD_MM * sinf(o->theta_rad) + lat * cosf(o->theta_rad),
                 -1000.0f / t_us);
    }
    mean /= GRAY_SENSOR_COUNT;
    r->last_gray_mean = mean;
    float gx = 0, gy = 0, spread = 0;
    bool grad_ok = grad_fit(&r->gray_window, SOUND_FIT_RIDGE, &gx, &gy, &spread);
    bool arrived = r->audio_dir > 0 && mean >= GRAY_BLACK_US * (1.0f - GRAY_ARRIVE_FRACTION);
    soundnav_out_t nav = {0};
    if (r->audio_dir == 0 || arrived) {
        drive_pivot(&r->drive, 0, 0);          /* stop, no trim */
    } else {
        soundnav_step(&(const soundnav_params_t){
                .speed = SOUND_SPEED, .kp = SOUND_HEADING_KP, .max_turn = SOUND_MAX_TURN,
                .pivot_speed = SOUND_PIVOT_SPEED, .pivot_enter_deg = SOUND_PIVOT_ENTER_DEG,
                .pivot_exit_deg = SOUND_PIVOT_EXIT_DEG, .weave_pwm = SOUND_WEAVE_PWM,
                .weave_period_s = SOUND_WEAVE_PERIOD_MS / 1000.0f, .grad_min = SOUND_GRAD_MIN,
                .smooth = SOUND_DIR_SMOOTH, .center_x = GRAY_CENTER_X_MM, .center_y = GRAY_CENTER_Y_MM,
                .half_size = GRAY_FIELD_HALF_MM, .margin = GRAY_EDGE_MARGIN_MM },
            &r->sound_state, now_ms / 1000.0f, o->x_mm, o->y_mm, o->theta_rad * 180.0f / PI_F,
            grad_ok, gx, gy, r->audio_dir, &nav);
        if (nav.pivoting || (nav.left == 0 && nav.right == 0)) drive_pivot(&r->drive, nav.left, nav.right);
        else drive_command(&r->drive, nav.left, nav.right);
    }
    if (now_ms - r->last_print_ms >= 300) {
        r->last_print_ms = now_ms;
        log_printf("SOUND %s%s odom=(%.0f,%.0f,%.0f deg) cam=%s gray=%.0f raw %u %u %u %u %u%s grad=%.4f spread=%.0f want=%.0f err=%.0f %s%s%s cmd=%ld,%ld\n",
               r->audio_dir < 0 ? "WHITE" : r->audio_dir > 0 ? "BLACK" : "waiting-for-tone", arrived ? " ARRIVED" : "",
               o->x_mm, o->y_mm, fmodf(o->theta_rad * 180.0f / PI_F, 360.0f), r->pose_fresh ? "visible" : "covered",
               mean, (unsigned)g.us[0], (unsigned)g.us[1], (unsigned)g.us[2], (unsigned)g.us[3], (unsigned)g.us[4],
               g.timeout_mask ? " TIMEOUT" : "", hypotf(gx, gy), spread, nav.desired_deg, nav.error_deg,
               nav.pivoting ? "PIVOT" : "DRIVE", nav.at_edge ? " AT-EDGE" : "",
               nav.using_gradient ? "" : " (gradient weak: holding)", (long)r->drive.cmd_l, (long)r->drive.cmd_r);
    }
}

/* At the target: average GRAY_MEASURE_SAMPLES fresh readings, then report position and reflectance. */
static void measure_step(robot_t *r)
{
    gray_sample_t g;
    if (!sampler_latest(&g) || g.seq == r->gray_seq_used) return;
    r->gray_seq_used = g.seq;
    r->meas_sum += gray_mean_us(&g);
    if (++r->meas_n < GRAY_MEASURE_SAMPLES) return;
    r->measuring = false;
    float mean = r->meas_sum / r->meas_n, ref = r->gray_ref_us[r->nav_field];
    r->last_gray_mean = mean;
    float x, y, th;
    robot_pose(r, &x, &y, &th);
    float tx = r->gray_target[r->nav_field][0], ty = r->gray_target[r->nav_field][1];
    char gray[96];
    if (ref > 0.0f)
        snprintf(gray, sizeof gray, "gray %.0f us, reference %.0f us (%+.0f %%)", (double)mean, (double)ref,
                 (double)(100.0f * (mean - ref) / ref));
    else
        snprintf(gray, sizeof gray, "gray %.0f us (no reference: record one with key %d)", (double)mean, r->nav_field);
    log_printf("ARRIVED %s target (%.0f,%.0f): %s (%.0f,%.0f) %.0f mm off, camera (%d,%d) %.0f mm off%s; %s\n",
               target_name[r->nav_field], tx, ty, r->blind ? "blind estimate" : "estimate", x, y, r->arrive_mm,
               r->pose.x_mm, r->pose.y_mm,
               hypotf(r->pose.x_mm - tx, r->pose.y_mm - ty), r->pose_fresh ? "" : " (camera stale)", gray);
    beep(BEEP_OK);
    r->last_stop_reason = r->nav_field == 1 ? "at white target" : "at black target";
    r->nav_field = 0;
}

/* GRAY_NAV_GOTO: a tone picks a target; drive there on the pose estimate, then measure. */
static void target_step(robot_t *r, uint32_t now_ms)
{
    if (r->tone_new) {
        r->tone_new = false;
        int f = r->tone_field;
        float cx = r->gray_target[0][0], cy = r->gray_target[0][1];
        float lim = GRAY_FIELD_HALF_MM - GRAY_EDGE_MARGIN_MM;
        if (f != 1 && f != 2) {
            log_printf("Tone field %d has no target: ignored.\n", f);
        } else if (fabsf(r->gray_target[f][0] - cx) > lim || fabsf(r->gray_target[f][1] - cy) > lim) {
            log_printf("%s target (%.0f,%.0f) is outside the gray field: refused.\n", target_name[f],
                       r->gray_target[f][0], r->gray_target[f][1]);
        } else {
            goto_start(&r->nav, r->gray_target[f][0], r->gray_target[f][1]);
            r->nav_field = f;
            r->measuring = r->nav_paused = false;
            drive_reset(&r->drive, r->now);
            log_printf("Tone -> %s target (%.0f,%.0f).\n", target_name[f], r->nav.tx, r->nav.ty);
        }
    }
    if (r->measuring) { measure_step(r); return; }
    if (r->nav_field == 0 || !r->nav.active) { drive_stop(&r->drive); return; }

    /* Same rule as the lap (R8), with a longer allowance: short trips are fine on the encoders. In blind
     * mode the camera is not used at all, so its silence does not matter. */
    int32_t since_cam = (int32_t)(now_ms - r->last_cam_ms);
    if (!r->blind && (!r->est.valid || since_cam > GRAY_DEAD_RECKON_MS)) {
        if (!r->nav_paused) log_printf("No camera sample for %ld ms: waiting before going on.\n", (long)since_cam);
        r->nav_paused = true;
        drive_reset(&r->drive, r->now);
        return;
    }
    if (r->nav_paused) { r->nav_paused = false; log_printf("Camera back: going on to the %s target.\n", target_name[r->nav_field]); }

    goto_out_t o;
    if (goto_tick(r, GRAY_TARGET_SPEED, GRAY_TARGET_CAPTURE_MM, target_name[r->nav_field], &o)) {
        r->arrive_mm = o.dist_mm;
        r->measuring = true;
        r->meas_n = 0;
        r->meas_sum = 0.0f;
    }
}

/* ---- Camera-less localization (key L) ---- */
void blind_set(robot_t *r, bool on, bool use_gray, bool from_estimate)
{
    if (on == r->blind) return;
    loc_cmd_t c = { .active = on, .use_gray = use_gray };
    const char *from = "the camera pose";
    if (c.active) {
        if (from_estimate && r->est.valid) {   /* after the trip to the centre: camera + encoder estimate */
            pose_est_get(&r->est, &c.x, &c.y, &c.th);
            from = "the pose estimate";
        } else if (r->pose_fresh) {  /* the camera is used ONCE, to know where the robot starts */
            c.x = r->pose.x_mm; c.y = r->pose.y_mm; c.th = r->pose.angle_ddeg * DDEG_TO_RAD;
        } else {                  /* no camera at all: the robot must be on the known start spot */
            from = "the start spot";
            c.x = LOC_START_X_MM; c.y = LOC_START_Y_MM; c.th = LOC_START_DEG * (PI_F / 180.0f);
        }
        c.sigma_xy = LOC_START_SIGMA_MM;
        c.sigma_th = LOC_START_SIGMA_DEG * (PI_F / 180.0f);
        r->loc.valid = false;
        r->gyro_total_rad = r->odo_total_rad = 0.0f;
        log_printf("BLIND mode ON: pose from encoders + %s%s only, starting at %s (%.0f,%.0f,%.0f deg). "
                   "The camera is only logged for comparison. L again to turn it off.\n",
                   r->gyro_ok ? "gyro" : "encoder heading", use_gray ? " + gray map" : " (gray map OFF)", from,
                   c.x, c.y, c.th * (180.0f / PI_F));
    } else {
        log_printf("BLIND mode OFF: back to camera + encoders.\n");
    }
    r->blind = c.active;
    r->blind_gray = c.active && use_gray;
    xQueueOverwrite(loc_cmd_mailbox, &c);
}

void blind_toggle(robot_t *r, bool use_gray)
{
    blind_set(r, !r->blind, use_gray, false);
}

/* Blind mode: every 500 ms, the filter estimate against the camera (ground truth, not used). */
void blind_report(robot_t *r)
{
    uint32_t now_ms = to_ms_since_boot(r->now);
    if (!r->blind || !r->loc.valid || now_ms - r->last_loc_print_ms < 500) return;
    r->last_loc_print_ms = now_ms;
    float err = hypotf(r->loc.x - r->pose.x_mm, r->loc.y - r->pose.y_mm);
    float herr = wrap_rad(r->loc.th - r->pose.angle_ddeg * DDEG_TO_RAD) * (180.0f / PI_F);
    log_printf("LOC blind=(%.0f,%.0f,%.0f deg) spread=%.0f ess=%.0f upd=%lu | cam=(%d,%d,%.0f deg)%s err=%.0f mm %.0f deg | "
               "turned gyro %.0f enc %.0f deg | locate pass max %lu us\n",
               r->loc.x, r->loc.y, r->loc.th * (180.0f / PI_F), r->loc.spread_mm, r->loc.ess, (unsigned long)r->loc.updates,
               r->pose.x_mm, r->pose.y_mm, r->pose.angle_ddeg / 10.0f, r->pose_fresh ? "" : " (stale)", err, herr,
               r->gyro_total_rad * (180.0f / PI_F), r->odo_total_rad * (180.0f / PI_F), (unsigned long)r->loc.pass_max_us);
}

/* ---- Gray-field survey (key M) ---- */
typedef struct {                         /* 24 B: 1600 samples fit next to the rest of the RAM  */
    uint16_t t_cs;                       /* time, 10 ms units since the survey started    */
    int16_t est_x, est_y, est_th;        /* pose estimate: mm, mm, 0.1 deg                */
    int16_t cam_x, cam_y;                /* last camera position received                 */
    uint16_t us[GRAY_SENSOR_COUNT];      /* S1..S5 discharge time (GRAY_TIMEOUT_US = timeout) */
    uint8_t cam_cs;                      /* age of that camera sample, 10 ms units (255 = 2.5 s or more) */
    uint8_t wp;                          /* zigzag point being driven to                  */
} map_sample_t;

static map_sample_t map_buf[GRAYMAP_MAX_SAMPLES];
static int map_count;
static uint32_t map_dropped, map_seq_used, map_t0_ms;
static float map_last_x, map_last_y;     /* where the last sample was taken */

void graymap_begin(robot_t *r)
{
    if (!r->encoders_ready || !r->est.valid || !r->pose_fresh) {
        log_printf("Survey refused: encoders=%s estimate=%s camera pose=%s (all three are needed).\n",
                   r->encoders_ready ? "ok" : "FAIL", r->est.valid ? "ok" : "none yet",
                   r->pose_fresh ? "fresh" : "stale");
        return;
    }
    r->map_n = graymap_plan(GRAYMAP_X0_MM + GRAYMAP_MARGIN_MM, GRAYMAP_X1_MM - GRAYMAP_MARGIN_MM,
                            GRAYMAP_Y0_MM + GRAYMAP_MARGIN_MM, GRAYMAP_Y1_MM - GRAYMAP_MARGIN_MM,
                            GRAYMAP_LANE_MM, GRAYMAP_PASSES, r->map_wp, GRAYMAP_MAX_WP);
    if (r->map_n == 0) { log_printf("Survey refused: empty plan.\n"); return; }
    r->map_i = 0;
    map_count = 0;
    map_dropped = 0;
    map_t0_ms = to_ms_since_boot(r->now);
    map_last_x = map_last_y = 1e9f;
    r->map_anchor_ms = 0;
    r->map_stalls = 0;
    r->nav_paused = false;
    goto_start(&r->nav, r->map_wp[0][0], r->map_wp[0][1]);
    drive_reset(&r->drive, r->now);
    r->state = MAPPING;
    r->last_stop_reason = "survey running";
    beep(BEEP_START);
    log_printf("SURVEY: %d passes, %d lanes %d mm apart over x %d..%d, y %d..%d, first point (%.0f,%.0f), a sample every %d mm "
               "(room for %d). X stops, N resumes, J dumps the samples.\n",
               GRAYMAP_PASSES, r->map_n / 2, GRAYMAP_LANE_MM, GRAYMAP_X0_MM + GRAYMAP_MARGIN_MM, GRAYMAP_X1_MM - GRAYMAP_MARGIN_MM,
               GRAYMAP_Y0_MM + GRAYMAP_MARGIN_MM, GRAYMAP_Y1_MM - GRAYMAP_MARGIN_MM, r->map_wp[0][0], r->map_wp[0][1],
               GRAYMAP_SAMPLE_MM, GRAYMAP_MAX_SAMPLES);
}

/* Even points are lane starts (reach the point), odd ones lane ends (drive along the lane line). */
static void map_start_wp(robot_t *r)
{
    int i = r->map_i;
    if (i % 2 == 1) goto_start_line(&r->nav, r->map_wp[i - 1][0], r->map_wp[i - 1][1], r->map_wp[i][0], r->map_wp[i][1]);
    else goto_start(&r->nav, r->map_wp[i][0], r->map_wp[i][1]);
}

/* Key N: go on from the point where the survey stopped (stall, X, batteries changed without a reset),
 * keeping the samples already stored. */
void graymap_resume(robot_t *r)
{
    if (r->map_n == 0 || r->map_i >= r->map_n) { log_printf("Nothing to resume: press M for a new survey.\n"); return; }
    if (!r->encoders_ready || !r->est.valid || !r->pose_fresh) { log_printf("Resume refused: needs encoders, estimate and camera.\n"); return; }
    r->map_anchor_ms = 0;
    r->map_stalls = 0;
    r->nav_paused = false;
    map_start_wp(r);
    drive_reset(&r->drive, r->now);
    r->state = MAPPING;
    r->last_stop_reason = "survey running";
    beep(BEEP_START);
    log_printf("SURVEY resumed at point %d/%d (%d samples kept).\n", r->map_i + 1, r->map_n, map_count);
}

/* One sample every GRAYMAP_SAMPLE_MM driven (not by time), so the samples are spread evenly over the
 * floor whatever the speed, and none are spent while stopped or turning in place. */
static void map_record(robot_t *r, uint32_t now_ms)
{
    gray_sample_t g;
    if (r->nav.aligning) return;
    float x, y, th;
    pose_est_get(&r->est, &x, &y, &th);
    if (hypotf(x - map_last_x, y - map_last_y) < GRAYMAP_SAMPLE_MM) return;
    if (!sampler_latest(&g) || g.seq == map_seq_used) return;
    map_seq_used = g.seq;
    map_last_x = x;
    map_last_y = y;
    if (map_count >= GRAYMAP_MAX_SAMPLES) { ++map_dropped; return; }
    uint32_t cam_cs = (now_ms - r->last_cam_ms) / 10u;
    map_sample_t *s = &map_buf[map_count++];
    s->t_cs = (uint16_t)((now_ms - map_t0_ms) / 10u);
    s->est_x = (int16_t)lroundf(x);
    s->est_y = (int16_t)lroundf(y);
    s->est_th = (int16_t)lroundf(th * (1800.0f / PI_F));
    s->cam_x = r->pose.x_mm;
    s->cam_y = r->pose.y_mm;
    for (int j = 0; j < GRAY_SENSOR_COUNT; ++j) s->us[j] = (uint16_t)g.us[j];
    s->cam_cs = cam_cs > 255u ? 255u : (uint8_t)cam_cs;
    s->wp = (uint8_t)r->map_i;
}

void graymap_step(robot_t *r)
{
    if (r->state != MAPPING) return;
    uint32_t now_ms = to_ms_since_boot(r->now);
    map_record(r, now_ms);

    int32_t since_cam = (int32_t)(now_ms - r->last_cam_ms);
    if (!r->est.valid || since_cam > GRAY_DEAD_RECKON_MS) {
        if (!r->nav_paused) log_printf("SURVEY: no camera sample for %ld ms: waiting.\n", (long)since_cam);
        r->nav_paused = true;
        drive_reset(&r->drive, r->now);
        return;
    }
    if (r->nav_paused) { r->nav_paused = false; log_printf("SURVEY: camera back, going on.\n"); }

    /* Stall: motors on but the pose has not moved 15 mm or turned 5 deg for GRAYMAP_STALL_MS (survey 1
     * pushed ~40 s against the sheet edge at (370, -528)). Skip that point; stop after 3 skips. */
    float px, py, pth;
    pose_est_get(&r->est, &px, &py, &pth);
    bool moved = hypotf(px - r->map_anchor[0], py - r->map_anchor[1]) > 15.0f ||
                 fabsf(wrap_rad(pth - r->map_anchor[2])) > 5.0f * (PI_F / 180.0f);
    if (moved || r->map_anchor_ms == 0) {
        r->map_anchor[0] = px; r->map_anchor[1] = py; r->map_anchor[2] = pth;
        r->map_anchor_ms = now_ms;
    }
    bool stalled = now_ms - r->map_anchor_ms > GRAYMAP_STALL_MS;
    if (stalled) {
        r->map_anchor_ms = now_ms;
        if (++r->map_stalls >= 3) {
            drive_stop(&r->drive);
            r->state = DONE;
            r->last_stop_reason = "survey stalled";
            beep(BEEP_FAIL);
            log_printf("SURVEY stopped: stuck 3 times (last at %.0f,%.0f). %d samples stored. Press J to dump them.\n",
                       px, py, map_count);
            return;
        }
        log_printf("SURVEY: stuck at (%.0f,%.0f) for %d ms: skipping point %d.\n", px, py, GRAYMAP_STALL_MS, r->map_i + 1);
    }

    char label[16];
    snprintf(label, sizeof label, "map %d/%d", r->map_i + 1, r->map_n);
    goto_out_t o;
    if (!stalled && !goto_tick(r, GRAYMAP_SPEED, GRAYMAP_CAPTURE_MM, label, &o)) return;
    if (++r->map_i < r->map_n) {
        map_start_wp(r);
        return;
    }
    r->state = DONE;
    r->last_stop_reason = "survey complete";
    beep(BEEP_OK);
    log_printf("SURVEY complete: %d samples stored (%lu dropped, buffer full). Press J to dump them.\n",
               map_count, (unsigned long)map_dropped);
}

void graymap_dump(void)
{
    printf("#GRAYMAP_BEGIN samples=%d dropped=%lu passes=%d lane=%d sample_mm=%d sensor_fwd=%d x0=%d x1=%d y0=%d y1=%d\n",
           map_count, (unsigned long)map_dropped, GRAYMAP_PASSES, GRAYMAP_LANE_MM, GRAYMAP_SAMPLE_MM, GRAY_SENSOR_FORWARD_MM,
           GRAYMAP_X0_MM, GRAYMAP_X1_MM, GRAYMAP_Y0_MM, GRAYMAP_Y1_MM);
    printf("G,t_ms,est_x,est_y,est_th_ddeg,cam_x,cam_y,cam_ms,s1,s2,s3,s4,s5,timeout_mask,wp\n");
    for (int i = 0; i < map_count; ++i) {
        const map_sample_t *s = &map_buf[i];
        unsigned mask = 0;
        for (int j = 0; j < GRAY_SENSOR_COUNT; ++j) if (s->us[j] >= GRAY_TIMEOUT_US) mask |= 1u << j;
        printf("G,%lu,%d,%d,%d,%d,%d,%u,%u,%u,%u,%u,%u,%u,%u\n", 10ul * s->t_cs, s->est_x, s->est_y, s->est_th,
               s->cam_x, s->cam_y, 10u * s->cam_cs, s->us[0], s->us[1], s->us[2], s->us[3], s->us[4], mask, s->wp);
        if ((i & 31) == 31) vTaskDelay(1);   /* let the USB stack drain */
    }
    printf("#GRAYMAP_END\n");
}

void sound_step(robot_t *r)
{
    if (r->begin_sound) { r->begin_sound = false; sound_begin(r); }
    if (r->state != SOUND) return;
    uint32_t now_ms = to_ms_since_boot(r->now);
    if (GRAY_NAV_GOTO && r->sound_phase == SND_LISTEN) { target_step(r, now_ms); return; }
    if (r->new_pose_sample && r->pose_fresh) use_camera(r);
    if (r->sound_phase == SND_SPIN) spin_step(r, now_ms);
    else if (now_ms >= r->next_ctl_ms) listen_step(r, now_ms);
}
