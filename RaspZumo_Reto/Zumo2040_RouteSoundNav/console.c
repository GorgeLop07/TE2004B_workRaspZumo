/* USB serial console: one key per command, plus the periodic status line. */
#include "robot.h"
#include <stdio.h>
#include "motors.h"
#include "mcp2515.h"
#include "audio_can.h"
#include "sampler.h"
#include "perf.h"

const char *state_name(route_state_t s)
{
    switch (s) {
        case CAN_MONITOR: return "CAN_MONITOR";
        case RUNNING: return "RUNNING";
        case PAUSED_DATA_LOSS: return "PAUSED_DATA_LOSS";
        case SOUND: return "SOUND";
        default: return "DONE";
    }
}

static void print_help(void)
{
    printf("Keys: B start lap (or button A, or the 1000 Hz tone while idle) | G go to gray centre now | W / K simulate white / black tone | + / - lap speed |\n"
           "      [ / ] faster / slower curves (slow-down radius) | < / > turn gain |\n"
           "      R read the gray sensors | Z calibration turn again | X stop | D dump lap log | C test CAN TX | H help\n");
}

static void can_test_tx(void)
{
    static uint8_t seq;
    can_frame_t f = { .id = 0x7F0, .dlc = 4, .data = { 0x5A, 0x55, seq++, 0xA5 } };
    if (mcp2515_send_message(&f)) printf("TX ID=0x%03X Data=5A 55 %02X A5\n", (unsigned)f.id, f.data[2]);
    else printf("TX failed ID=0x%03X (no CAN ACK or MCP2515 TX error)\n", (unsigned)f.id);
}

void console_poll(robot_t *r, bool *button_start)
{
    int k = getchar_timeout_us(0);
    r->start_request = *button_start || k == 'b' || k == 'B' || r->tone_start;
    r->tone_start = false;
    if (k >= 'A' && k <= 'Z') k += 'a' - 'A';
    bool lap_busy = r->state == RUNNING || r->state == PAUSED_DATA_LOSS;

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
    case 'w': r->audio_dir = -1; printf("Simulated tone: go to WHITE.\n"); break;
    case 'k': r->audio_dir = +1; printf("Simulated tone: go to BLACK.\n"); break;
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
    case '<': case '>':   /* wheel speed difference multiplier (tracks slip in curves) */
        if (lap_busy) break;
        r->turn_gain += (k == '<') ? -0.05f : 0.05f;
        if (r->turn_gain < 0.8f) r->turn_gain = 0.8f;
        if (r->turn_gain > 2.0f) r->turn_gain = 2.0f;
        printf("Turn gain = %.2f. Applies to the next lap (B).\n", (double)r->turn_gain);
        break;
    case 'r': {
        gray_sample_t g;
        if (sampler_latest(&g))
            printf("GRAY S1=%u S2=%u S3=%u S4=%u S5=%u us (timeout mask 0x%02X; larger = darker)\n",
                   (unsigned)g.us[0], (unsigned)g.us[1], (unsigned)g.us[2], (unsigned)g.us[3], (unsigned)g.us[4],
                   (unsigned)g.timeout_mask);
        break;
    }
    case 'z': if (r->state == SOUND) { r->begin_sound = true; printf("New calibration turn requested.\n"); } break;
    case 'g':
        if (r->state == CAN_MONITOR || r->state == DONE || r->state == SOUND) {
            r->transfer_request = true;
            printf("Go to gray centre requested.\n");
        }
        break;
    case 'd':
        if (!lap_busy) {
            char meta[320];
            snprintf(meta, sizeof meta, "path_pts=%d path_len=%.0f cruise=%d min=%d slow_r=%d track=%.0f corner_r=%.0f enc_ticks_per_pwm_100ms=%.3f "
                     "est_mm_per_tick=%.4f est_track=%.0f est_gain_xy=%.2f est_gain_th=%.2f lookahead=%d-%d turn_gain=%.2f",
                     r->path.count, r->path.length, r->lap_cruise, (int)(ROUTE_MIN_SPEED * r->lap_k), r->lap_slow_r,
                     (double)ROUTE_TRACK_WIDTH_MM, (double)ROUTE_CORNER_RADIUS_MM, (double)ROUTE_ENCODER_TICKS_PER_PWM_100MS,
                     (double)ROUTE_EST_MM_PER_TICK, (double)ROUTE_EST_TRACK_MM, (double)ROUTE_EST_GAIN_XY,
                     (double)ROUTE_EST_GAIN_TH, ROUTE_LOOKAHEAD_MIN_MM, ROUTE_LOOKAHEAD_MAX_MM, (double)r->turn_gain);
            runlog_dump(&r->runlog, meta);
        }
        break;
    case 'c': if (r->state == CAN_MONITOR) can_test_tx(); break;
    default: break;
    }
}

/* One line per second. */
void console_status(robot_t *r)
{
    static absolute_time_t last;
    if (absolute_time_diff_us(last, r->now) < 1000000) return;
    last = r->now;
    sampler_stats_t ss;
    sampler_stats(&ss);
    long can_age = r->have_pose ? (long)(absolute_time_diff_us(r->last_can_rx, r->now) / 1000) : -1;
    printf("[%s] CAN=%s frames=%lu pose_frames=%lu age=%ldms | x=%d y=%d ang=%.1f | idx=%d/%d %s audio=%s gray=%.0f | core0 loop max=%luus | core1 gray reads=%lu last=%luus max=%luus | stop=%s\n",
           state_name(r->state), r->pose_fresh ? "fresh" : "stale", (unsigned long)r->rx_frames,
           (unsigned long)r->rx_pose_frames, can_age, r->pose.x_mm, r->pose.y_mm, r->pose.angle_ddeg / 10.0f,
           r->path_idx, r->ap->count, r->phase == PHASE_LAP ? "lap" : "to-centre",
           r->audio_dir < 0 ? "WHITE" : r->audio_dir > 0 ? "BLACK" : "none", r->last_gray_mean,
           (unsigned long)perf_loop_max_us(), (unsigned long)ss.samples, (unsigned long)ss.last_read_us,
           (unsigned long)ss.max_read_us, r->last_stop_reason);
    if (r->rx_frames == 0)
        printf("  No CAN frames at all: check MCP2515 wiring, CANH/CANL, 500 kbps, and that the Pico 2 W is on.\n");
}
