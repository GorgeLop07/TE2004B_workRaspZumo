#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "pico/stdlib.h"
#include "button.h"
#include "motors.h"
#include "mcp2515.h"
#include "lp_can.h"
#include "encoders.h"
#include "route_config.h"
#include "path.h"
#include "runlog.h"
#include "audio_can.h"
#include "graylevel.h"
#include "gradient.h"
#include "soundnav.h"
#include "odometry.h"
#include "spinscan.h"

#define PI_F 3.14159265358979323846f

typedef enum {
    CAN_MONITOR,
    RUNNING,
    PAUSED_DATA_LOSS,
    SOUND,
    DONE
} route_state_t;

typedef enum { PHASE_LAP, PHASE_CENTER } route_phase_t;

typedef struct { float x, y; } point_t;

static const char *state_name(route_state_t s)
{
    switch (s) {
        case CAN_MONITOR: return "CAN_MONITOR";
        case RUNNING: return "RUNNING";
        case PAUSED_DATA_LOSS: return "PAUSED_DATA_LOSS";
        case SOUND: return "SOUND";
        default: return "DONE";
    }
}

static int32_t wrap_ddeg(int32_t angle)
{
    while (angle > 1800) angle -= 3600;
    while (angle < -1800) angle += 3600;
    return angle;
}

static float radians_to_ddeg(float radians)
{
    return radians * (1800.0f / PI_F);
}

static point_t waypoint_point(uint8_t id)
{
    point_t p = { route_waypoints[id].x_mm, route_waypoints[id].y_mm };
    return p;
}

static float distance_to(const lp_data_t *pose, point_t p)
{
    float dx = (float)pose->x_mm - p.x;
    float dy = (float)pose->y_mm - p.y;
    return sqrtf(dx * dx + dy * dy);
}

static bool pose_usable(const lp_data_t *pose)
{
    return (pose->status & (LP_STATUS_VALID | LP_STATUS_FRESH)) ==
           (LP_STATUS_VALID | LP_STATUS_FRESH);
}

static int clamp_speed(int value)
{
    if (value > ROUTE_MAX_SPEED) return ROUTE_MAX_SPEED;
    if (value < -ROUTE_MAX_SPEED) return -ROUTE_MAX_SPEED;
    return value;
}

static int32_t clamp_encoder_trim(float value)
{
    if (value > ROUTE_ENCODER_MAX_TRIM) return ROUTE_ENCODER_MAX_TRIM;
    if (value < -ROUTE_ENCODER_MAX_TRIM) return -ROUTE_ENCODER_MAX_TRIM;
    return (int32_t)lroundf(value);
}

static void update_encoder_trim(int32_t previous_left_command,
                                int32_t previous_right_command,
                                int32_t left_delta, int32_t right_delta,
                                int32_t elapsed_ms,
                                float *left_integral, float *right_integral,
                                int32_t *left_trim, int32_t *right_trim)
{
    if (elapsed_ms <= 0 || elapsed_ms > 500) return;

    const int32_t commands[2] = { previous_left_command, previous_right_command };
    const int32_t deltas[2] = { left_delta, right_delta };
    float *integrals[2] = { left_integral, right_integral };
    int32_t *trims[2] = { left_trim, right_trim };
    const float interval_scale = (float)elapsed_ms / 100.0f;

    for (unsigned i = 0; i < 2; ++i) {
        int32_t command = commands[i];
        if (command == 0) {
            *integrals[i] = 0.0f;
            *trims[i] = 0;
            continue;
        }

        int direction = command < 0 ? -1 : 1;
        float target_ticks = abs(command) * ROUTE_ENCODER_TICKS_PER_PWM_100MS * interval_scale;
        float measured_ticks = deltas[i] * direction;
        float error = target_ticks - measured_ticks;
        *integrals[i] += error;
        if (*integrals[i] > ROUTE_ENCODER_MAX_INTEGRAL)
            *integrals[i] = ROUTE_ENCODER_MAX_INTEGRAL;
        if (*integrals[i] < -ROUTE_ENCODER_MAX_INTEGRAL)
            *integrals[i] = -ROUTE_ENCODER_MAX_INTEGRAL;
        *trims[i] = clamp_encoder_trim(ROUTE_ENCODER_KP * error +
                                       ROUTE_ENCODER_KI * *integrals[i]);
    }
}

static int32_t apply_encoder_trim(int32_t command, int32_t trim)
{
    if (command == 0) return 0;
    int direction = command < 0 ? -1 : 1;
    int magnitude = abs(command) + trim;
    if (magnitude < 0) magnitude = 0;
    return clamp_speed(direction * magnitude);
}

static void print_can_frame(const char *direction, const can_frame_t *frame)
{
    printf("%s ID=0x%03X DLC=%u Data=", direction,
           (unsigned)frame->id, frame->dlc);
    for (uint8_t i = 0; i < frame->dlc && i < 8; ++i) {
        printf("%02X ", frame->data[i]);
    }
    printf("\n");
}

static bool send_can_diagnostic(uint8_t sequence)
{
    can_frame_t frame = { .id = 0x7F0, .dlc = 4, /* 0x102 is the audio command */
                          .data = { 0x5A, 0x55, sequence, 0xA5 } };
    if (mcp2515_send_message(&frame)) {
        print_can_frame("TX", &frame);
        return true;
    } else {
        printf("TX failed ID=0x%03X (no CAN ACK or MCP2515 TX error)\n",
               (unsigned)frame.id);
        return false;
    }
}

/* Path speed profile for a chosen lap cruise speed. Min speed, braking/acceleration per mm and the
 * pure-pursuit lookahead all scale with cruise/ROUTE_CRUISE_SPEED, so faster laps brake earlier
 * and look further ahead (tuned in the PC simulation). */
static path_params_t lap_path_params(int cruise)
{
    float k = (float)cruise / ROUTE_CRUISE_SPEED;
    path_params_t p = {
        .spacing_mm = ROUTE_PATH_SPACING_MM,
        .tangent_scale = ROUTE_PATH_TANGENT_SCALE,
        .cruise_speed = (float)cruise,
        .min_speed = ROUTE_MIN_SPEED * k,
        .slow_radius_mm = ROUTE_SLOW_RADIUS_MM,
        .decel_per_mm = ROUTE_DECEL_PER_MM * k,
        .accel_per_mm = ROUTE_ACCEL_PER_MM * k,
        .end_speed = ROUTE_END_SPEED,
    };
    return p;
}

int main(void)
{
    stdio_init_all();
    motors_init();
    motors_set_speeds(0, 0);
    sleep_ms(1500);

    printf("\nZumo 2040 ordered route follower\n");
    printf("Route calibrated: %s | %s\n",
           ROUTE_CALIBRATED ? "YES" : "NO", ROUTE_COORDINATE_NOTES);
    printf("Order: P14 -> P1 -> ... -> P14\n");
    if (!ROUTE_CALIBRATED) {
        printf("Motion disabled: survey all 14 waypoints and document camera coordinates first.\n");
    }

    mcp2515_init();
    uint8_t reset_canstat = mcp2515_read_register(MCP2515_CANSTAT);
    printf("MCP2515 CANSTAT after reset=0x%02X (configuration mode should read 0x80)\n",
           reset_canstat);
    if ((reset_canstat & MCP2515_MODE_MASK) != MCP2515_MODE_CONFIG) {
        printf("MCP2515 SPI/register check failed; inspect MISO, MOSI, SCK, CS and power.\n");
        while (true) { motors_set_speeds(0, 0); sleep_ms(100); }
    }
    if (!mcp2515_set_bitrate_500kbps_8mhz() ||
        !mcp2515_set_mode(MCP2515_MODE_NORMAL)) {
        printf("MCP2515 setup failed (CANSTAT=0x%02X CANCTRL=0x%02X); motors remain stopped.\n",
               mcp2515_read_register(MCP2515_CANSTAT),
               mcp2515_read_register(MCP2515_CANCTRL));
        while (true) { motors_set_speeds(0, 0); sleep_ms(100); }
    }

    bool encoders_ready = encoders_init();
    printf("Wheel encoders: %s (left GP12/13, right GP8/9; MCP2515 INT must be disconnected from GP12)\n",
           encoders_ready ? "ready" : "initialization failed");

    static path_t path;
    float route_xy[ROUTE_ORDER_COUNT][2];
    for (int i = 0; i < ROUTE_ORDER_COUNT; ++i) {
        route_xy[i][0] = route_waypoints[route_order[i]].x_mm;
        route_xy[i][1] = route_waypoints[route_order[i]].y_mm;
    }
    const path_params_t path_params = {
        .spacing_mm = ROUTE_PATH_SPACING_MM,
        .tangent_scale = ROUTE_PATH_TANGENT_SCALE,
        .cruise_speed = ROUTE_CRUISE_SPEED,
        .min_speed = ROUTE_MIN_SPEED,
        .slow_radius_mm = ROUTE_SLOW_RADIUS_MM,
        .decel_per_mm = ROUTE_DECEL_PER_MM,
        .accel_per_mm = ROUTE_ACCEL_PER_MM,
        .end_speed = ROUTE_END_SPEED,
    };
    if (!path_build(&path, (const float (*)[2])route_xy, ROUTE_ORDER_COUNT, true, &path_params)) {
        printf("Path generation failed (too many points); motors remain stopped.\n");
        while (true) { motors_set_speeds(0, 0); sleep_ms(100); }
    }
    int waypoint_path_idx[ROUTE_ORDER_COUNT];
    {
        int from = 0;
        for (int i = 0; i < ROUTE_ORDER_COUNT; ++i) {
            from = path_closest(&path, route_xy[i][0], route_xy[i][1], from, path.count);
            if (i == ROUTE_ORDER_COUNT - 1) from = path.count - 1;
            waypoint_path_idx[i] = from;
        }
    }
    printf("Smooth path: %d points, %.0f mm long.\n", path.count, path.length);

    graylevel_init();
    static path_t center_path;
    const path_t *ap = &path;      /* path followed in RUNNING: the lap, then the transfer to the centre */
    route_phase_t phase = PHASE_LAP;
    const path_params_t center_params = {
        .spacing_mm = ROUTE_PATH_SPACING_MM,
        .tangent_scale = ROUTE_PATH_TANGENT_SCALE,
        .cruise_speed = CENTER_CRUISE_SPEED,
        .min_speed = CENTER_MIN_SPEED,
        .slow_radius_mm = ROUTE_SLOW_RADIUS_MM,
        .decel_per_mm = ROUTE_DECEL_PER_MM,
        .accel_per_mm = ROUTE_ACCEL_PER_MM,
        .end_speed = CENTER_END_SPEED,
    };
    const soundnav_params_t sound_params = {
        .speed = SOUND_SPEED, .kp = SOUND_HEADING_KP, .max_turn = SOUND_MAX_TURN,
        .pivot_speed = SOUND_PIVOT_SPEED, .pivot_enter_deg = SOUND_PIVOT_ENTER_DEG,
        .pivot_exit_deg = SOUND_PIVOT_EXIT_DEG, .weave_pwm = SOUND_WEAVE_PWM,
        .weave_period_s = SOUND_WEAVE_PERIOD_MS / 1000.0f, .grad_min = SOUND_GRAD_MIN,
        .smooth = SOUND_DIR_SMOOTH, .center_x = GRAY_CENTER_X_MM, .center_y = GRAY_CENTER_Y_MM,
        .half_size = GRAY_FIELD_HALF_MM, .margin = GRAY_EDGE_MARGIN_MM,
    };
    static grad_window_t gray_window;
    soundnav_state_t sound_state;
    soundnav_reset(&sound_state);
    grad_reset(&gray_window, SOUND_FIT_WINDOW);
    int audio_dir = 0;             /* -1 toward white, +1 toward black, 0 no command yet */
    bool have_audio_seq = false;
    uint8_t last_audio_seq = 0;
    route_state_t paused_from = RUNNING;
    bool transfer_request = false; /* begin the trip to the gray field centre */
    float last_gray_mean = 0.0f;
    int lap_cruise = ROUTE_CRUISE_SPEED;   /* adjustable with + / - before each lap */
    float lap_k = 1.0f;
    /* Sound mode runs on encoders + gray sensors (the camera may be covered). */
    typedef enum { SND_SPIN, SND_LISTEN } sound_phase_t;
    sound_phase_t sound_phase = SND_LISTEN;
    odom_t odom;
    odom_set(&odom, 0.0f, 0.0f, 0.0f);
    float odom_track_drive = ROUTE_TRACK_WIDTH_MM, odom_track_pivot = ODOM_PIVOT_TRACK_MM;
    float white_ref = GRAY_WHITE_US, black_ref = GRAY_BLACK_US;
    static spinscan_t scan;
    float gray_off[GRAY_SENSOR_COUNT] = {0};
    bool begin_sound = false;
    uint32_t spin_start_ms = 0, next_read_ms = 0, next_ctl_ms = 0, last_sound_print_ms = 0;
    float spin_theta0 = 0.0f, spin_last_theta = 0.0f, cam_total = 0.0f, cam_last = 0.0f;
    int cam_samples = 0;
    bool cam_have_last = false;

    button button_b = BUTTON_INIT(button_b_is_pressed);
    /* No physical button C: on the Zumo 2040 it shares GPIO0 with the MCP2515 MISO line. */
    route_state_t state = CAN_MONITOR;
    lp_data_t pose = {0};
    bool have_pose = false, have_sequence = false;
    uint8_t last_sequence = 0;
    absolute_time_t last_can_rx = get_absolute_time();
    absolute_time_t last_sequence_progress = get_absolute_time();
    absolute_time_t last_report = get_absolute_time();
    static runlog_t runlog;
    int path_idx = 0;
    int next_wp = 1; /* route_order[0] is the P14 start point */
    bool pivoting = false;
    uint32_t rx_frames = 0, rx_pose_frames = 0;
    absolute_time_t last_heartbeat = get_absolute_time();
    const char *last_stop_reason = "none yet";
    int32_t left = 0, right = 0;
    int32_t req_left = 0, req_right = 0; /* commands before the encoder trim */
    uint8_t diagnostic_sequence = 0;
    int32_t encoder_left_count = 0, encoder_right_count = 0;
    int32_t encoder_last_left_count = 0, encoder_last_right_count = 0;
    int32_t encoder_left_window = 0, encoder_right_window = 0;
    int32_t encoder_trim_left = 0, encoder_trim_right = 0;
    float encoder_integral_left = 0.0f, encoder_integral_right = 0.0f;
    bool encoder_count_baseline = encoders_ready &&
        encoders_read(&encoder_last_left_count, &encoder_last_right_count);
    bool encoder_feedback_active = false;
    absolute_time_t last_encoder_feedback = get_absolute_time();

    printf("USB monitor active (press H for help). Status every 1 s; RX frames print while parked.\n");
    printf("Lap: camera x/y/heading only. Afterwards: centre of the gray field, then sound mode (tones over CAN 0x102).\n");
    printf("Keys: B lap | G go to gray centre now | W/K simulate white/black tone | R read gray sensors | X stop | D dump log | H help\n");

    while (true) {
        can_frame_t frame;
        bool new_pose_sample = false;
        if (encoders_ready && encoders_read(&encoder_left_count, &encoder_right_count)) {
            if (encoder_count_baseline) {
                int32_t dl_ticks = encoder_left_count - encoder_last_left_count;
                int32_t dr_ticks = encoder_right_count - encoder_last_right_count;
                encoder_left_window += dl_ticks;
                encoder_right_window += dr_ticks;
                odom_update(&odom, dl_ticks, dr_ticks, ODOM_MM_PER_TICK, odom_track_drive, odom_track_pivot);
            } else {
                encoder_count_baseline = true;
            }
            encoder_last_left_count = encoder_left_count;
            encoder_last_right_count = encoder_right_count;
        }
        if (mcp2515_read_message(&frame)) {
            ++rx_frames;
            /* Frame-by-frame prints only while parked; during a run they would
             * bury the control lines (20 Hz). */
            bool verbose_rx = state == CAN_MONITOR || state == DONE;
            if (verbose_rx) print_can_frame("RX", &frame);
            if (lp_unpack(&frame, &pose)) {
                ++rx_pose_frames;
                have_pose = true;
                last_can_rx = get_absolute_time();
                if (!have_sequence || pose.seq != last_sequence) {
                    last_sequence = pose.seq;
                    have_sequence = true;
                    last_sequence_progress = get_absolute_time();
                    new_pose_sample = true;
                }
                if (verbose_rx)
                    printf("RX POSE x=%d mm y=%d mm angle=%.1f deg status=0x%02X seq=%u\n",
                           pose.x_mm, pose.y_mm, pose.angle_ddeg / 10.0f,
                           pose.status, pose.seq);
            } else {
                uint8_t field, aseq;
                int snr;
                float amp;
                if (audio_unpack(&frame, &field, &snr, &amp, &aseq) &&
                    (!have_audio_seq || aseq != last_audio_seq)) {
                    have_audio_seq = true;
                    last_audio_seq = aseq;
                    if (field == SOUND_WHITE_FIELD) audio_dir = -1;
                    else if (field == SOUND_BLACK_FIELD) audio_dir = +1;
                    printf("AUDIO CMD field=%u snr=%d dB amp=%.2f seq=%u -> %s%s\n", field, snr, amp, aseq,
                           field == SOUND_WHITE_FIELD ? "go to WHITE" :
                           field == SOUND_BLACK_FIELD ? "go to BLACK" : "unknown field, ignored",
                           state == SOUND ? "" : " (stored; acts in SOUND state)");
                }
            }
        }

        int terminal_command = getchar_timeout_us(0);
        bool test_pressed = terminal_command == 'c' || terminal_command == 'C';
        bool start_pressed = button_check(&button_b) == 1 ||
            terminal_command == 'b' || terminal_command == 'B';
        absolute_time_t now = get_absolute_time();
        if (terminal_command >= 32 && terminal_command < 127)
            printf("[key '%c' received, state=%s]\n", terminal_command, state_name(state));
        if (terminal_command == 'h' || terminal_command == 'H' || terminal_command == '?') {
            printf("Keys: B start lap | G go to gray centre now (skip the lap) | W / K simulate white / black tone |\n"
                   "      + / - lap speed | R read the 5 gray sensors | 1/2 store white/black reference here | Z calibration turn again | X stop motors | D dump lap log | C test CAN TX | H help\n"
                   "Status line every 1 s: CAN=fresh/stale, frames received, pose, distance to P14.\n");
        }
        if (terminal_command == 'x' || terminal_command == 'X') {
            if (state == RUNNING || state == PAUSED_DATA_LOSS || state == SOUND) {
                state = DONE;
                last_stop_reason = "manual stop (X)";
                left = right = 0;
                printf("Manual stop: motors off, state=DONE. Press B to start again.\n");
            }
            motors_set_speeds(0, 0);
        }
        if (terminal_command == 'w' || terminal_command == 'W') {
            audio_dir = -1;
            printf("Simulated tone: go to WHITE.\n");
        }
        if (terminal_command == 'k' || terminal_command == 'K') {
            audio_dir = +1;
            printf("Simulated tone: go to BLACK.\n");
        }
        if ((terminal_command == '+' || terminal_command == '=' || terminal_command == '-') &&
            state != RUNNING && state != PAUSED_DATA_LOSS) {
            lap_cruise += (terminal_command == '-') ? -250 : 250;
            if (lap_cruise < 1000) lap_cruise = 1000;
            if (lap_cruise > ROUTE_LAP_CRUISE_LIMIT) lap_cruise = ROUTE_LAP_CRUISE_LIMIT;
            printf("Lap cruise speed = %d PWM (reference 2500 = %.0f s lap; ~%.0f mm/s). Applies to the next lap (B).\n",
                   lap_cruise, 52.0f * 2500.0f / lap_cruise, lap_cruise * 0.0755f);
        }
        if (terminal_command == '1' || terminal_command == '2') {
            uint32_t g[GRAY_SENSOR_COUNT];
            graylevel_read_us(g);
            float m = 0.0f;
            for (int j = 0; j < GRAY_SENSOR_COUNT; ++j) m += (float)g[j] - gray_off[j];
            m /= GRAY_SENSOR_COUNT;
            if (terminal_command == '1') white_ref = m; else black_ref = m;
            printf("%s reference = %.0f us (offset-corrected mean). To keep it set GRAY_%s_US %.0f in route_config.h. White ref=%.0f black ref=%.0f\n",
                   terminal_command == '1' ? "WHITE" : "BLACK", m, terminal_command == '1' ? "WHITE" : "BLACK", m, white_ref, black_ref);
        }
        if ((terminal_command == 'r' || terminal_command == 'R') &&
            state != RUNNING) {
            uint32_t g[GRAY_SENSOR_COUNT];
            uint32_t to = graylevel_read_us(g);
            printf("GRAY S1=%u S2=%u S3=%u S4=%u S5=%u us (timeout mask 0x%02X; larger = darker)\n",
                   (unsigned)g[0], (unsigned)g[1], (unsigned)g[2], (unsigned)g[3], (unsigned)g[4], (unsigned)to);
        }
        if (state == SOUND && (terminal_command == 'z' || terminal_command == 'Z')) {
            begin_sound = true;
            printf("New calibration turn requested.\n");
        }
        if ((state == CAN_MONITOR || state == DONE || state == SOUND) &&
            (terminal_command == 'g' || terminal_command == 'G')) {
            transfer_request = true;
            printf("Go to gray centre requested.\n");
        }
        if (state != RUNNING &&
            (terminal_command == 'd' || terminal_command == 'D')) {
            char meta[200];
            snprintf(meta, sizeof meta,
                     "path_pts=%d path_len=%.0f lookahead=%d-%d cruise=%d min=%d slow_r=%d track=%.0f tangent=%.2f enc_ticks_per_pwm_100ms=%.3f",
                     path.count, path.length, (int)(ROUTE_LOOKAHEAD_MIN_MM * lap_k), (int)(ROUTE_LOOKAHEAD_MAX_MM * lap_k),
                     lap_cruise, (int)(ROUTE_MIN_SPEED * lap_k), ROUTE_SLOW_RADIUS_MM,
                     (double)ROUTE_TRACK_WIDTH_MM, (double)ROUTE_PATH_TANGENT_SCALE,
                     (double)ROUTE_ENCODER_TICKS_PER_PWM_100MS);
            runlog_dump(&runlog, meta);
        }
        if (state == CAN_MONITOR && test_pressed) {
            uint8_t sequence = diagnostic_sequence++;
            send_can_diagnostic(sequence);
        }
        bool can_alive = have_pose &&
            absolute_time_diff_us(last_can_rx, now) < ROUTE_CAN_TIMEOUT_MS * 1000;
        bool sequence_alive = have_sequence &&
            absolute_time_diff_us(last_sequence_progress, now) < ROUTE_SEQUENCE_TIMEOUT_MS * 1000;
        bool pose_fresh = can_alive && sequence_alive && pose_usable(&pose);

        if ((state == CAN_MONITOR || state == DONE || state == SOUND) && start_pressed) {
            float d_start = have_pose ? distance_to(&pose, waypoint_point(route_order[0])) : -1.0f;
            printf("Start requested: calibrated=%d encoders=%s can_alive=%d seq_alive=%d status=0x%02X pose_fresh=%d dist_to_P14=%.0f mm (limit %u)\n",
                   ROUTE_CALIBRATED, encoders_ready ? "ok" : "FAIL", can_alive, sequence_alive,
                   pose.status, pose_fresh, d_start, ROUTE_START_RADIUS_MM);
            if (!ROUTE_CALIBRATED) {
                printf("Start refused: waypoint table is uncalibrated.\n");
            } else if (!encoders_ready) {
                printf("Start refused: wheel encoder initialization failed.\n");
            } else if (!pose_fresh) {
                printf("Start refused: waiting for valid, fresh CAN pose sequence.\n");
            } else {
                uint8_t start_id = route_order[0];
                float start_distance = distance_to(&pose, waypoint_point(start_id));
                if (start_distance <= ROUTE_START_RADIUS_MM) {
                    phase = PHASE_LAP;
                    lap_k = (float)lap_cruise / ROUTE_CRUISE_SPEED;
                    {
                        path_params_t pp = lap_path_params(lap_cruise);
                        if (!path_build(&path, (const float (*)[2])route_xy, ROUTE_ORDER_COUNT, true, &pp))
                            printf("Path rebuild failed.\n");
                    }
                    ap = &path;
                    path_idx = 0;
                    runlog_reset(&runlog);
                    next_wp = 1;
                    encoder_left_window = encoder_right_window = 0;
                    encoder_trim_left = encoder_trim_right = 0;
                    encoder_integral_left = encoder_integral_right = 0.0f;
                    encoder_feedback_active = false;
                    pivoting = false;
                    last_encoder_feedback = now;
                    state = RUNNING;
                    printf("Route start accepted at P14 (lap cruise %d PWM); following the smooth path toward P1. Heading=%.1f deg. Waiting for the next camera sample...\n",
                           lap_cruise, pose.angle_ddeg / 10.0f);
                } else {
                    printf("Start refused: P14 distance %.0f mm (limit %u mm).\n",
                           start_distance, ROUTE_START_RADIUS_MM);
                }
            }
        }

        if (state == RUNNING || state == PAUSED_DATA_LOSS) {
            if (!pose_fresh) {
                if (state != PAUSED_DATA_LOSS) {
                    printf("Pose/sequence stale; stopping motors.\n");
                    paused_from = state;
                }
                state = PAUSED_DATA_LOSS;
                left = right = 0;
                req_left = req_right = 0;
                motors_set_speeds(0, 0);
                encoder_trim_left = encoder_trim_right = 0;
                encoder_integral_left = encoder_integral_right = 0.0f;
                encoder_feedback_active = false;
                encoder_left_window = encoder_right_window = 0;
            } else {
                if (state == PAUSED_DATA_LOSS) {
                    state = paused_from;
                    printf("Fresh pose sequence restored; resuming %s.\n", state_name(state));
                }

                if (new_pose_sample) {
                    absolute_time_t feedback_now = get_absolute_time();
                    int32_t feedback_left_delta = encoder_left_window;
                    int32_t feedback_right_delta = encoder_right_window;
                    if (encoder_feedback_active) {
                        int32_t feedback_elapsed_ms = (int32_t)(
                            absolute_time_diff_us(last_encoder_feedback, feedback_now) / 1000);
                        update_encoder_trim(req_left, req_right,
                                            feedback_left_delta, feedback_right_delta,
                                            feedback_elapsed_ms,
                                            &encoder_integral_left, &encoder_integral_right,
                                            &encoder_trim_left, &encoder_trim_right);
                    } else {
                        encoder_feedback_active = true;
                    }
                    encoder_left_window = encoder_right_window = 0;
                    last_encoder_feedback = feedback_now;

                    /* Progress along the smooth path (forward search only). */
                    path_idx = path_closest(ap, pose.x_mm, pose.y_mm,
                                            path_idx, ROUTE_SEARCH_WINDOW_PTS);
                    int next_i = path_idx < ap->count - 1 ? path_idx + 1 : path_idx;
                    int prev_i = path_idx < ap->count - 1 ? path_idx : path_idx - 1;
                    float tx = ap->pts[next_i].x - ap->pts[prev_i].x;
                    float ty = ap->pts[next_i].y - ap->pts[prev_i].y;
                    float tlen = hypotf(tx, ty);
                    /* Signed: positive when the robot is to the left of the path direction. */
                    float signed_xte = tlen > 1e-3f ?
                        (tx * (pose.y_mm - ap->pts[path_idx].y) -
                         ty * (pose.x_mm - ap->pts[path_idx].x)) / tlen : 0.0f;
                    float cross_track = hypotf(pose.x_mm - ap->pts[path_idx].x,
                                               pose.y_mm - ap->pts[path_idx].y);
                    while (phase == PHASE_LAP && next_wp < ROUTE_ORDER_COUNT &&
                           path_idx >= waypoint_path_idx[next_wp]) {
                        printf("Passed %s (seq=%u, off path %.0f mm).\n",
                               route_waypoints[route_order[next_wp]].name,
                               pose.seq, cross_track);
                        ++next_wp;
                    }

                    float to_center = hypotf(pose.x_mm - GRAY_CENTER_X_MM, pose.y_mm - GRAY_CENTER_Y_MM);
                    if (phase == PHASE_CENTER && (to_center < CENTER_CAPTURE_MM ||
                        (path_idx >= ap->count - 1 && cross_track < ROUTE_LOST_DISTANCE_MM))) {
                        left = right = req_left = req_right = 0;
                        motors_set_speeds(0, 0);
                        begin_sound = true;
                        last_stop_reason = "at gray centre";
                        printf("At the gray field centre (%.0f mm off). Starting sound mode.\n", to_center);
                    } else if (path_idx >= ap->count - 1 && cross_track < ROUTE_LOST_DISTANCE_MM) {
                        left = right = req_left = req_right = 0;
                        motors_set_speeds(0, 0);
                        if (ROUTE_GRAY_ENABLED) {
                            last_stop_reason = "lap complete";
                            printf("One lap complete at P14. Heading to the gray field centre.\n");
                            transfer_request = true;
                        } else {
                            state = DONE;
                            last_stop_reason = "lap complete";
                            printf("One lap complete at P14. Motors stopped. Press B to run again.\n");
                        }
                    } else if (cross_track > ROUTE_LOST_DISTANCE_MM) {
                        state = DONE;
                        left = right = 0;
                        motors_set_speeds(0, 0);
                        last_stop_reason = "too far from path";
                        printf("Robot is %.0f mm from the path (limit %u): stopped (pose x=%d y=%d, path point x=%.0f y=%.0f). Press B to restart.\n",
                               cross_track, ROUTE_LOST_DISTANCE_MM, pose.x_mm, pose.y_mm,
                               ap->pts[path_idx].x, ap->pts[path_idx].y);
                    } else {
                        /* Pure pursuit: aim at a point a lookahead distance ahead
                         * on the path; the circle through the robot and that point
                         * gives the curvature to command. */
                        float v = ap->pts[path_idx].speed;
                        float kk = (phase == PHASE_LAP) ? lap_k : 1.0f;   /* speed scale of this path */
                        float ratio = (v - ROUTE_MIN_SPEED * kk) /
                                      ((ROUTE_CRUISE_SPEED - ROUTE_MIN_SPEED) * kk);
                        if (ratio < 0.0f) ratio = 0.0f;
                        if (ratio > 1.0f) ratio = 1.0f;
                        float lookahead = kk * (ROUTE_LOOKAHEAD_MIN_MM +
                            ratio * (ROUTE_LOOKAHEAD_MAX_MM - ROUTE_LOOKAHEAD_MIN_MM));
                        int look_idx = path_lookahead_index(ap, path_idx, lookahead);
                        float dx = ap->pts[look_idx].x - pose.x_mm;
                        float dy = ap->pts[look_idx].y - pose.y_mm;
                        float dist = sqrtf(dx * dx + dy * dy);
                        int32_t alpha = wrap_ddeg((int32_t)lroundf(
                            radians_to_ddeg(atan2f(dy, dx))) - pose.angle_ddeg);

                        int32_t abs_alpha = abs(alpha);
                        if (abs_alpha > ROUTE_PIVOT_ENTER_DDEG) pivoting = true;
                        else if (abs_alpha <= ROUTE_PIVOT_EXIT_DDEG) pivoting = false;

                        float curvature = 0.0f;
                        if (pivoting) {
                            /* Static friction needs full pivot PWM, so no trim. */
                            left = alpha > 0 ? -ROUTE_PIVOT_SPEED : ROUTE_PIVOT_SPEED;
                            right = -left;
                            req_left = left;
                            req_right = right;
                            encoder_trim_left = encoder_trim_right = 0;
                            encoder_integral_left = encoder_integral_right = 0.0f;
                        } else {
                            /* Near the end the lookahead point gets very close and k would
                             * explode: use at least the minimum lookahead, then cap k. */
                            float eff_dist = dist > ROUTE_LOOKAHEAD_MIN_MM * kk ? dist : ROUTE_LOOKAHEAD_MIN_MM * kk;
                            curvature = 2.0f * sinf(alpha * (PI_F / 1800.0f)) / eff_dist;
                            if (curvature > ROUTE_MAX_CURVATURE) curvature = ROUTE_MAX_CURVATURE;
                            if (curvature < -ROUTE_MAX_CURVATURE) curvature = -ROUTE_MAX_CURVATURE;
                            float half_track = ROUTE_TRACK_WIDTH_MM * 0.5f;
                            /* Positive curvature = left turn: right wheel faster. */
                            float want_left = v * (1.0f - curvature * half_track);
                            float want_right = v * (1.0f + curvature * half_track);
                            /* If the outer wheel would exceed the limit, scale BOTH wheels so the
                             * commanded curvature is kept (clipping one wheel would flatten the turn). */
                            float peak = fmaxf(fabsf(want_left), fabsf(want_right));
                            if (peak > ROUTE_MAX_SPEED - ROUTE_ENCODER_MAX_TRIM) {
                                float scale = (ROUTE_MAX_SPEED - ROUTE_ENCODER_MAX_TRIM) / peak;
                                want_left *= scale;
                                want_right *= scale;
                            }
                            int32_t requested_left = clamp_speed((int)lroundf(want_left));
                            int32_t requested_right = clamp_speed((int)lroundf(want_right));
                            req_left = requested_left;
                            req_right = requested_right;
                            left = apply_encoder_trim(requested_left, encoder_trim_left);
                            right = apply_encoder_trim(requested_right, encoder_trim_right);
                        }
                        motors_set_speeds(left, right);

                        runlog_sample_t sample = {
                            .t_ms = to_ms_since_boot(now),
                            .x_mm = pose.x_mm, .y_mm = pose.y_mm,
                            .angle_ddeg = pose.angle_ddeg, .seq = pose.seq,
                            .pivoting = pivoting, .path_idx = (uint16_t)path_idx,
                            .xte_mm = signed_xte, .alpha_ddeg = (int16_t)alpha,
                            .curvature = curvature, .speed = (int16_t)lroundf(v),
                            .cmd_left = (int16_t)left, .cmd_right = (int16_t)right,
                            .enc_left = (int16_t)feedback_left_delta,
                            .enc_right = (int16_t)feedback_right_delta,
                            .trim_left = (int16_t)encoder_trim_left,
                            .trim_right = (int16_t)encoder_trim_right,
                        };
                        if (phase == PHASE_LAP) runlog_add(&runlog, &sample);

                        if (absolute_time_diff_us(last_report, now) >= 200000) {
                            last_report = now;
                            long seq_age_ms = (long)(absolute_time_diff_us(last_sequence_progress, now) / 1000);
                            printf("%s %s next=%s seq=%u seq_age=%ldms x=%d y=%d s=%.0f/%.0f xte=%.0f alpha=%.1f k=%.4f v=%.0f enc=%ld,%ld trim=%ld,%ld cmd=%ld,%ld\n",
                                   state_name(state), pivoting ? "PIVOT" : "ARC",
                                   next_wp < ROUTE_ORDER_COUNT ? route_waypoints[route_order[next_wp]].name : "-",
                                   pose.seq, seq_age_ms, pose.x_mm, pose.y_mm,
                                   ap->pts[path_idx].s, ap->length, cross_track,
                                   alpha / 10.0f, curvature, v,
                                   (long)feedback_left_delta, (long)feedback_right_delta,
                                   (long)encoder_trim_left, (long)encoder_trim_right,
                                   (long)left, (long)right);
                        }
                    }
                }
            }
        }

        if (transfer_request) {
            transfer_request = false;
            if (!ROUTE_GRAY_ENABLED || !encoders_ready || !pose_fresh) {
                printf("Transfer refused: needs gray enabled, encoders ok and a fresh pose.\n");
                state = state == RUNNING ? DONE : state;
            } else {
                float cx = GRAY_CENTER_X_MM, cy = GRAY_CENTER_Y_MM;
                float xy[2][2] = { { (float)pose.x_mm, (float)pose.y_mm }, { cx, cy } };
                if (hypotf(xy[0][0] - cx, xy[0][1] - cy) < CENTER_CAPTURE_MM) {
                    printf("Already at the gray centre.\n");
                    begin_sound = true;
                } else if (!path_build(&center_path, (const float (*)[2])xy, 2, false, &center_params)) {
                    printf("Could not build the path to the centre.\n");
                    state = DONE;
                } else {
                    phase = PHASE_CENTER;
                    ap = &center_path;
                    path_idx = 0;
                    pivoting = false;
                    encoder_left_window = encoder_right_window = 0;
                    encoder_trim_left = encoder_trim_right = 0;
                    encoder_integral_left = encoder_integral_right = 0.0f;
                    encoder_feedback_active = false;
                    last_encoder_feedback = now;
                    state = RUNNING;
                    printf("Path to the gray centre (%.0f,%.0f): %.0f mm. Turning toward it, then driving.\n", cx, cy, center_path.length);
                }
            }
        }
        if (begin_sound) {
            begin_sound = false;
            left = right = req_left = req_right = 0;
            motors_set_speeds(0, 0);
            if (pose_fresh)
                odom_set(&odom, pose.x_mm, pose.y_mm, pose.angle_ddeg * (PI_F / 1800.0f));
            spinscan_reset(&scan);
            grad_reset(&gray_window, SOUND_FIT_WINDOW);
            soundnav_reset(&sound_state);
            audio_dir = 0;
            encoder_trim_left = encoder_trim_right = 0;
            encoder_integral_left = encoder_integral_right = 0.0f;
            encoder_feedback_active = false;
            encoder_left_window = encoder_right_window = 0;
            sound_phase = SND_SPIN;
            spin_start_ms = to_ms_since_boot(now);
            next_read_ms = spin_start_ms;
            spin_theta0 = odom.theta_rad;
            spin_last_theta = odom.theta_rad - 10.0f; /* forces a sample at once */
            cam_total = 0.0f;
            cam_samples = 0;
            cam_have_last = pose_fresh;
            cam_last = pose.angle_ddeg * (PI_F / 1800.0f);
            state = SOUND;
            printf("SOUND mode (encoders + gray sensors, camera optional): calibration turn, 360 deg in place...\n");
        }

        if (state == SOUND) {
            uint32_t now_ms = to_ms_since_boot(now);

            /* Camera, when visible: measures the real rotation during the turn, and afterwards
             * nudges the dead-reckoned pose (low gain: the camera data is ~150 ms old). */
            if (new_pose_sample && pose_fresh) {
                float cam_th = pose.angle_ddeg * (PI_F / 1800.0f);
                if (sound_phase == SND_SPIN) {
                    if (cam_have_last) {
                        float d = cam_th - cam_last;
                        while (d > PI_F) d -= 2.0f * PI_F;
                        while (d < -PI_F) d += 2.0f * PI_F;
                        cam_total += d;
                        ++cam_samples;
                    }
                    cam_last = cam_th;
                    cam_have_last = true;
                } else {
                    float jump = hypotf(pose.x_mm - odom.x_mm, pose.y_mm - odom.y_mm);
                    float gain = jump > 100.0f ? 1.0f : 0.1f;
                    odom.x_mm += gain * (pose.x_mm - odom.x_mm);
                    odom.y_mm += gain * (pose.y_mm - odom.y_mm);
                    if (!sound_state.pivoting) {
                        float d = cam_th - odom.theta_rad;
                        while (d > PI_F) d -= 2.0f * PI_F;
                        while (d < -PI_F) d += 2.0f * PI_F;
                        odom.theta_rad += gain * d;
                    }
                    if (jump > 100.0f) grad_reset(&gray_window, SOUND_FIT_WINDOW);
                }
            }

            if (sound_phase == SND_SPIN) {
                left = -SOUND_SPIN_PWM;
                right = SOUND_SPIN_PWM;
                req_left = left;
                req_right = right;
                motors_set_speeds(left, right);
                /* Sample by ANGLE, not by time: the robot may turn slowly (the first run turned
                 * ~15 deg/s) and a time-based buffer filled up before a full turn. */
                if (fabsf(odom.theta_rad - spin_last_theta) >= SOUND_SPIN_STEP_DEG * (PI_F / 180.0f)) {
                    spin_last_theta = odom.theta_rad;
                    uint32_t g[GRAY_SENSOR_COUNT];
                    float v[GRAY_SENSOR_COUNT];
                    graylevel_read_us(g);
                    for (int j = 0; j < GRAY_SENSOR_COUNT; ++j) v[j] = (float)g[j];
                    spinscan_add(&scan, odom.theta_rad, v);
                }
                float rot = spinscan_rotation_rad(&scan);
                /* The wheels slip when turning in place: the encoders over-count (first test: 362 deg
                 * counted, 251 deg real). With the camera visible, finish on the REAL rotation. */
                bool have_cam = cam_samples >= 6;
                bool spin_done = have_cam ? fabsf(cam_total) >= 2.0f * PI_F - 0.05f : rot >= 2.0f * PI_F;
                if (spin_done || rot >= 2.0f * PI_F * 2.2f || now_ms - spin_start_ms > SOUND_SPIN_TIMEOUT_MS) {
                    left = right = req_left = req_right = 0;
                    motors_set_speeds(0, 0);
                    float scale = 1.0f;
                    bool cam_ok = false;
                    if (cam_samples >= 12 && rot > 1.0f) {
                        float r = fabsf(cam_total) / rot;
                        if (r > 0.3f && r < 1.7f) { scale = r; cam_ok = true; }
                    }
                    float offs[GRAY_SENSOR_COUNT], sgx = 0, sgy = 0, snr = 0;
                    bool ok = spinscan_solve(&scan, GRAY_SENSOR_FORWARD_MM, GRAY_SENSOR_SPACING_MM,
                                             scale, offs, &sgx, &sgy, &snr);
                    if (!ok) {
                        printf("Calibration turn FAILED (rotated %.0f deg, %d samples). Press Z to repeat; no sensor offsets applied.\n",
                               rot * 180.0f / PI_F, scan.n);
                        for (int j = 0; j < GRAY_SENSOR_COUNT; ++j) gray_off[j] = 0.0f;
                    } else {
                        for (int j = 0; j < GRAY_SENSOR_COUNT; ++j) gray_off[j] = offs[j];
                        printf("Calibration turn: %.0f deg by encoders%s; sensor offsets S1..S5 = %.0f %.0f %.0f %.0f %.0f us\n",
                               rot * 180.0f / PI_F,
                               cam_ok ? "" : " (camera not available)", offs[0], offs[1], offs[2], offs[3], offs[4]);
                        if (snr >= SOUND_SPIN_MIN_SNR) {
                            sound_state.last_gx = sgx;
                            sound_state.last_gy = sgy;
                            sound_state.have_grad = true;
                            printf("  gradient |g|=%.2f us/mm, darker toward %.0f deg (0=+X, CCW), snr=%.1f. Waiting for a tone.\n",
                                   hypotf(sgx, sgy), atan2f(sgy, sgx) * 180.0f / PI_F, snr);
                        } else {
                            printf("  gradient too weak in this turn (snr=%.1f < %.1f): it will be found while moving. Waiting for a tone.\n",
                                   snr, (double)SOUND_SPIN_MIN_SNR);
                        }
                    }
                    if (cam_ok) {
                        odom_track_pivot /= scale;   /* camera saw `scale` x the rotation the encoders reported */
                        odom.theta_rad = spin_theta0 + (odom.theta_rad - spin_theta0) * scale;
                        printf("  odometry heading corrected with the camera: scale %.3f, effective pivot track %.1f mm\n", scale, odom_track_pivot);
                    }
                    grad_reset(&gray_window, SOUND_FIT_WINDOW);
                    encoder_left_window = encoder_right_window = 0;
                    encoder_feedback_active = false;
                    next_ctl_ms = now_ms + 500;   /* let the robot settle before moving */
                    sound_phase = SND_LISTEN;
                }
            } else if (now_ms >= next_ctl_ms) {
                next_ctl_ms = now_ms + SOUND_PERIOD_MS;
                int32_t fl = encoder_left_window, fr = encoder_right_window;
                if (encoder_feedback_active) {
                    int32_t el = (int32_t)(absolute_time_diff_us(last_encoder_feedback, now) / 1000);
                    update_encoder_trim(req_left, req_right, fl, fr, el,
                                        &encoder_integral_left, &encoder_integral_right,
                                        &encoder_trim_left, &encoder_trim_right);
                } else {
                    encoder_feedback_active = true;
                }
                encoder_left_window = encoder_right_window = 0;
                last_encoder_feedback = now;

                uint32_t gray[GRAY_SENSOR_COUNT];
                uint32_t gray_timeouts = graylevel_read_us(gray);
                float mean = 0.0f;                 /* offset-corrected reading, us (longer = darker) */
                float hr = odom.theta_rad;
                for (int j = 0; j < GRAY_SENSOR_COUNT; ++j) {
                    float t_us = (float)gray[j] - gray_off[j];
                    if (t_us < 5.0f) t_us = 5.0f;
                    mean += t_us;
                    /* The reading is a discharge TIME: near white it barely changes (47-60 us) while
                     * the surface changes a lot, so fit on the reflectance index 1000/t instead.
                     * Darkness = -index: it grows toward the dark side like the old value did. */
                    float darkness = -1000.0f / t_us;
                    float lat = (2 - j) * GRAY_SENSOR_SPACING_MM;   /* S1 is the leftmost */
                    grad_add(&gray_window,
                             odom.x_mm + GRAY_SENSOR_FORWARD_MM * cosf(hr) - lat * sinf(hr),
                             odom.y_mm + GRAY_SENSOR_FORWARD_MM * sinf(hr) + lat * cosf(hr), darkness);
                }
                mean /= GRAY_SENSOR_COUNT;
                last_gray_mean = mean;
                float gx = 0, gy = 0, spread = 0;
                bool grad_ok = grad_fit(&gray_window, SOUND_FIT_RIDGE, &gx, &gy, &spread);
                soundnav_out_t nav = {0};
                bool arrived = (audio_dir < 0 && white_ref > 0.0f && mean <= white_ref * (1.0f + GRAY_ARRIVE_FRACTION)) ||
                               (audio_dir > 0 && black_ref > 0.0f && mean >= black_ref * (1.0f - GRAY_ARRIVE_FRACTION));
                if (audio_dir == 0 || arrived) {
                    left = right = req_left = req_right = 0;
                    encoder_trim_left = encoder_trim_right = 0;
                    encoder_integral_left = encoder_integral_right = 0.0f;
                } else {
                    soundnav_step(&sound_params, &sound_state, now_ms / 1000.0f,
                                  odom.x_mm, odom.y_mm, hr * 180.0f / PI_F,
                                  grad_ok, gx, gy, audio_dir, &nav);
                    req_left = nav.left;
                    req_right = nav.right;
                    if (nav.pivoting || (nav.left == 0 && nav.right == 0)) {
                        left = nav.left;
                        right = nav.right;
                        encoder_trim_left = encoder_trim_right = 0;
                        encoder_integral_left = encoder_integral_right = 0.0f;
                    } else {
                        left = apply_encoder_trim(clamp_speed(nav.left), encoder_trim_left);
                        right = apply_encoder_trim(clamp_speed(nav.right), encoder_trim_right);
                    }
                }
                motors_set_speeds(left, right);
                if (now_ms - last_sound_print_ms >= 300) {
                    last_sound_print_ms = now_ms;
                    printf("SOUND %s%s odom=(%.0f,%.0f,%.0f deg) cam=%s gray=%.0f raw %u %u %u %u %u%s grad=%.4f spread=%.0f want=%.0f err=%.0f %s%s%s cmd=%ld,%ld\n",
                           audio_dir < 0 ? "WHITE" : audio_dir > 0 ? "BLACK" : "waiting-for-tone", arrived ? " ARRIVED" : "",
                           odom.x_mm, odom.y_mm, fmodf(hr * 180.0f / PI_F, 360.0f), pose_fresh ? "visible" : "covered",
                           mean, (unsigned)gray[0], (unsigned)gray[1], (unsigned)gray[2], (unsigned)gray[3], (unsigned)gray[4],
                           gray_timeouts ? " TIMEOUT" : "", hypotf(gx, gy), spread, nav.desired_deg, nav.error_deg,
                           nav.pivoting ? "PIVOT" : "DRIVE", nav.at_edge ? " AT-EDGE" : "",
                           nav.using_gradient ? "" : " (gradient weak: holding)", (long)left, (long)right);
                }
            }
        }

        if (state == DONE) {
            motors_set_speeds(0, 0);
        }
        if (absolute_time_diff_us(last_heartbeat, now) >= 1000000) {
            last_heartbeat = now;
            long can_age = have_pose ? (long)(absolute_time_diff_us(last_can_rx, now) / 1000) : -1;
            printf("[%s] CAN=%s frames=%lu pose_frames=%lu can_age=%ldms seq=%u | x=%d y=%d ang=%.1f st=0x%02X | dist_to_P14=%.0f | idx=%d/%d | %s audio=%s gray=%.0f odom=(%.0f,%.0f) | last_stop=%s\n",
                   state_name(state), pose_fresh ? "fresh" : "stale",
                   (unsigned long)rx_frames, (unsigned long)rx_pose_frames, can_age, pose.seq,
                   pose.x_mm, pose.y_mm, pose.angle_ddeg / 10.0f, pose.status,
                   have_pose ? distance_to(&pose, waypoint_point(route_order[0])) : -1.0f,
                   path_idx, ap->count, phase == PHASE_LAP ? "lap" : "to-centre",
                   audio_dir < 0 ? "WHITE" : audio_dir > 0 ? "BLACK" : "none", last_gray_mean,
                   odom.x_mm, odom.y_mm, last_stop_reason);
            if (rx_frames == 0)
                printf("  No CAN frames at all: check MCP2515 wiring, CANH/CANL, 500 kbps, and that the Pico 2 W sender is on.\n");
        }
        sleep_ms(ROUTE_LOOP_PERIOD_MS);
    }
}
