/* USB serial console (runs inside the control task): one key per command, plus the status snapshot
 * for the monitor task, which prints it. */
#include "robot.h"
#include <stdio.h>
#include "motors.h"
#include "mcp2515.h"
#include "audio_can.h"
#include "sampler.h"
#include "can_task.h"
#include "monitor.h"
#include "survey.h"
#include "flightlog.h"

const char *state_name(route_state_t s)
{
    switch (s) {
        case CAN_MONITOR: return "CAN_MONITOR";
        case RUNNING: return "RUNNING";
        case PAUSED_DATA_LOSS: return "PAUSED_DATA_LOSS";
        case SOUND: return "SOUND";
        case MAPPING: return "MAPPING";
        default: return "DONE";
    }
}

static void print_help(void)
{
    printf("Keys: B start lap (or button A, or the 1000 Hz tone while idle) | G go to gray centre now | W / K simulate white / black tone | + / - lap speed |\n"
           "      M survey the gray field (zigzag, stores pose + gray) | N resume it | J dump the survey samples (CSV) |\n"
           "      L blind mode: steer on encoders + gyro only, gray checked at the target (camera just logged) | O the same + gray map in the filter (experimental) |\n"
           "      0 / 1 / 2 record the gray centre / white / black target at the robot's camera pose (robot still on the spot) |\n"
           "      [ / ] faster / slower curves (slow-down radius) | < / > turn gain | ( / ) straight lookahead | { / } ramps |\n"
           "      R read the gray sensors | Z calibration turn again | X stop | D dump lap log | C test CAN TX |\n"
           "      F dump the flight recorder (whole run: events + track every 250 ms, no cable needed) |\n"
           "      T task table (core, priority, CPU %%, stack) | V survey mode (A saves a point) | U undo point | S dump points | H help\n");
}

/* The CAN task owns the SPI bus: the frame goes to it through a queue. */
static void can_test_tx(void)
{
    static uint8_t seq;
    can_frame_t f = { .id = 0x7F0, .dlc = 4, .data = { 0x5A, 0x55, seq++, 0xA5 } };
    if (xQueueSend(can_tx_queue, &f, 0) != pdTRUE) printf("CAN TX queue full\n");
}

void console_poll(robot_t *r, bool *button_start)
{
    int k = getchar_timeout_us(0);
    r->start_request = *button_start || k == 'b' || k == 'B' || r->tone_start;
    r->tone_start = false;
    if (k >= 'A' && k <= 'Z') k += 'a' - 'A';
    bool lap_busy = r->state == RUNNING || r->state == PAUSED_DATA_LOSS || r->state == MAPPING;

    switch (k) {
    case 'h': case '?': print_help(); break;
    case 'x':
        if (lap_busy || r->state == SOUND) {
            r->state = DONE;
            r->last_stop_reason = "manual stop (X)";
            printf("Manual stop: motors off, state=DONE. Press B to start again.\n");
        }
        drive_stop(&r->drive);
        break;
    case 'w': case 'k':
        r->audio_dir = k == 'w' ? -1 : +1;
        r->tone_field = k == 'w' ? SOUND_WHITE_FIELD : SOUND_BLACK_FIELD;
        r->tone_new = true;
        printf("Simulated tone: go to %s.\n", k == 'w' ? "WHITE" : "BLACK");
        break;
    case '0': case '1': case '2': if (!lap_busy) sound_record_target(r, k - '0'); break;
    case 'm': if (!lap_busy) graymap_begin(r); break;
    case 'j': if (!lap_busy) graymap_dump(); break;
    case 'n': if (!lap_busy) graymap_resume(r); break;
    case 'l': if (!lap_busy) blind_toggle(r, false); break;   /* encoders + gyro: test 2, 19 mm median error */
    case 'o': if (!lap_busy) blind_toggle(r, true); break;    /* + gray map in the filter: 82 mm, experimental */
    case '+': case '=': case '-':
        if (lap_busy) break;
        r->lap_cruise += (k == '-') ? -250 : 250;
        if (r->lap_cruise < 1000) r->lap_cruise = 1000;
        if (r->lap_cruise > ROUTE_LAP_CRUISE_LIMIT) r->lap_cruise = ROUTE_LAP_CRUISE_LIMIT;
        printf("Lap cruise speed = %d PWM. Applies to the next lap (B).\n", r->lap_cruise);
        break;
    case '[': case ']':   /* curves are slowed below this radius (v ~ sqrt(R / radius)): smaller = faster curves */
        if (lap_busy) break;
        r->lap_slow_r += (k == '[') ? -25 : 25;
        if (r->lap_slow_r < 100) r->lap_slow_r = 100;
        if (r->lap_slow_r > 600) r->lap_slow_r = 600;
        printf("Curve slow-down radius = %d mm. Applies to the next lap (B).\n", r->lap_slow_r);
        break;
    case '<': case '>': { /* wheel speed difference multipliers (both turn directions) */
        if (lap_busy) break;
        float d = (k == '<') ? -0.05f : 0.05f;
        r->turn_gain_left = fminf(2.0f, fmaxf(0.6f, r->turn_gain_left + d));
        r->turn_gain_right = fminf(2.0f, fmaxf(0.6f, r->turn_gain_right + d));
        printf("Turn gain left %.2f right %.2f. Applies to the next lap (B).\n", (double)r->turn_gain_left, (double)r->turn_gain_right);
        break;
    }
    case '{': case '}':   /* acceleration and braking along the path (both, x ROUTE_ACCEL/DECEL_PER_MM) */
        if (lap_busy) break;
        r->ramp_k += (k == '{') ? -0.25f : 0.25f;
        if (r->ramp_k < 0.25f) r->ramp_k = 0.25f;
        if (r->ramp_k > 4.0f) r->ramp_k = 4.0f;
        printf("Ramps x%.2f: accel %.1f, brake %.1f PWM/mm at cruise 2500. Applies to the next lap (B).\n", (double)r->ramp_k,
               (double)(ROUTE_ACCEL_PER_MM * r->ramp_k), (double)(ROUTE_DECEL_PER_MM * r->ramp_k));
        break;
    case '(': case ')':   /* straight-line lookahead: shorter = tighter on the line, too short = weaving */
        if (lap_busy) break;
        r->look_max += (k == '(') ? -10 : 10;
        if (r->look_max < ROUTE_LOOKAHEAD_MIN_MM) r->look_max = ROUTE_LOOKAHEAD_MIN_MM;
        if (r->look_max > 300) r->look_max = 300;
        printf("Lookahead max = %d (straights at cruise 5000: %d mm). Applies to the next lap (B).\n", r->look_max,
               ROUTE_LOOKAHEAD_MIN_MM + 2 * (r->look_max - ROUTE_LOOKAHEAD_MIN_MM));
        break;
    case 'r': {
        gray_sample_t g;
        if (sampler_latest(&g))
            printf("GRAY S1=%u S2=%u S3=%u S4=%u S5=%u us (timeout mask 0x%02X; larger = darker)\n",
                   (unsigned)g.us[0], (unsigned)g.us[1], (unsigned)g.us[2], (unsigned)g.us[3], (unsigned)g.us[4],
                   (unsigned)g.timeout_mask);
        break;
    }
    case 'z': if (r->state == SOUND) { r->begin_sound = r->spin_request = true; printf("New calibration turn requested.\n"); } break;
    case 'g':
        if (r->state == CAN_MONITOR || r->state == DONE || r->state == SOUND) {
            flight_reset();          /* a run that starts with the trip to the centre */
            r->transfer_request = true;
            printf("Go to gray centre requested.\n");
        }
        break;
    case 'd':
        if (!lap_busy) {
            char meta[384];
            snprintf(meta, sizeof meta, "path_pts=%d path_len=%.0f cruise=%d min=%d slow_r=%d track=%.0f corner_r=%.0f enc_ticks_per_pwm_100ms=%.3f "
                     "est_mm_per_tick=%.4f est_track=%.0f est_gain_xy=%.2f est_gain_th=%.2f age_bias=%d lookahead=%d-%d turn_gain_l=%.2f turn_gain_r=%.2f ramp_k=%.2f",
                     r->path.count, r->path.length, r->lap_cruise, (int)(ROUTE_MIN_SPEED * r->lap_k), r->lap_slow_r,
                     (double)ROUTE_TRACK_WIDTH_MM, (double)ROUTE_CORNER_RADIUS_MM, (double)ROUTE_ENCODER_TICKS_PER_PWM_100MS,
                     (double)ROUTE_EST_MM_PER_TICK, (double)ROUTE_EST_TRACK_MM, (double)ROUTE_EST_GAIN_XY,
                     (double)ROUTE_EST_GAIN_TH, ROUTE_CAMERA_AGE_BIAS_MS, ROUTE_LOOKAHEAD_MIN_MM, r->look_max, (double)r->turn_gain_left, (double)r->turn_gain_right, (double)r->ramp_k);
            runlog_dump(&r->runlog, meta);
        }
        break;
    case 'c': if (r->state == CAN_MONITOR) can_test_tx(); break;
    case 't': monitor_request_table(); break;
    case 'f': if (!lap_busy) flight_request_dump(); break;
    case 'v': survey_toggle(r); break;
    case 'u': survey_undo(); break;
    case 's': if (!lap_busy) survey_dump(); break;
    default: break;
    }
}

/* Snapshot for the monitor task (mailbox), every 100 ms: the monitor prints it once per second. */
void console_publish_status(robot_t *r)
{
    static absolute_time_t last;
    if (absolute_time_diff_us(last, r->now) < 100000) return;
    last = r->now;
    control_status_t s = {
        .state = state_name(r->state), .phase = r->phase == PHASE_LAP ? "lap" : "to-centre",
        .audio = r->audio_dir < 0 ? "WHITE" : r->audio_dir > 0 ? "BLACK" : "none",
        .stop_reason = r->last_stop_reason, .pose_fresh = r->pose_fresh,
        .x_mm = r->pose.x_mm, .y_mm = r->pose.y_mm, .angle_ddeg = r->pose.angle_ddeg,
        .can_age_ms = r->have_pose ? (int32_t)(absolute_time_diff_us(r->last_can_rx, r->now) / 1000) : -1,
        .path_idx = r->path_idx, .path_count = r->ap->count, .gray_mean = r->last_gray_mean,
    };
    monitor_publish_status(&s);
}
