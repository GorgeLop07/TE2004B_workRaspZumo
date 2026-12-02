/* Sound mode, after the lap: at the centre of the gray field the robot (1) turns 360 deg in place to
 * calibrate the five sensors, then (2) listens: tone 1000 Hz = go to the white side, 1300 Hz = go to
 * the black side, steering with the reflectance gradient. Pose comes from the wheel encoders; the
 * camera only corrects it when it is visible. The five sensors are read by core 1 (sampler.c). */
#include "robot.h"
#include <stdio.h>
#include "monitor.h"
#include "sampler.h"

void sound_init(robot_t *r)
{
    odom_set(&r->odom, 0.0f, 0.0f, 0.0f);
    r->track_drive_mm = ROUTE_TRACK_WIDTH_MM;
    r->track_pivot_mm = ODOM_PIVOT_TRACK_MM;
    soundnav_reset(&r->sound_state);
    grad_reset(&r->gray_window, SOUND_FIT_WINDOW);
    r->sound_phase = SND_LISTEN;
}

void sound_begin(robot_t *r)
{
    drive_reset(&r->drive, r->now);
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
    if (!spinscan_solve(&r->scan, GRAY_SENSOR_FORWARD_MM, GRAY_SENSOR_SPACING_MM, scale, offs, &sgx, &sgy, &snr)) {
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
        float lat = (2 - j) * GRAY_SENSOR_SPACING_MM;          /* S1 is the leftmost */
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

void sound_step(robot_t *r)
{
    if (r->begin_sound) { r->begin_sound = false; sound_begin(r); }
    if (r->state != SOUND) return;
    uint32_t now_ms = to_ms_since_boot(r->now);
    if (r->new_pose_sample && r->pose_fresh) use_camera(r);
    if (r->sound_phase == SND_SPIN) spin_step(r, now_ms);
    else if (now_ms >= r->next_ctl_ms) listen_step(r, now_ms);
}
