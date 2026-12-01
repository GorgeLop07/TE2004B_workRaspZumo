/* Zumo 2040 route follower.
 *   core 0: control loop (10 ms) - encoders, CAN 0x101/0x102, state machine, motors, USB console
 *   core 1: reflectance sensors (sampler.c) - blocking RC reads kept out of the control loop
 */
#include <stdio.h>
#include "pico/stdlib.h"
#include "button.h"
#include "motors.h"
#include "mcp2515.h"
#include "audio_can.h"
#include "encoders.h"
#include "robot.h"
#include "sampler.h"
#include "perf.h"

static robot_t R;   /* ~150 KB: runlog + two paths; static so it is not on the stack */

static void poll_encoders(robot_t *r)
{
    int32_t l, rr;
    if (!r->encoders_ready || !encoders_read(&l, &rr)) return;
    if (r->encoder_baseline) {
        int32_t dl = l - r->enc_last_l, dr = rr - r->enc_last_r;
        drive_add_ticks(&r->drive, dl, dr);
        odom_update(&r->odom, dl, dr, ODOM_MM_PER_TICK, r->track_drive_mm, r->track_pivot_mm);
        pose_est_odometry(&r->est, &lap_est_params, to_ms_since_boot(r->now), dl, dr);
        r->log_enc_l += dl;
        r->log_enc_r += dr;
    }
    r->encoder_baseline = true;
    r->enc_last_l = l;
    r->enc_last_r = rr;
}

static void print_can_frame(const can_frame_t *f)
{
    printf("RX ID=0x%03X DLC=%u Data=", (unsigned)f->id, f->dlc);
    for (uint8_t i = 0; i < f->dlc && i < 8; ++i) printf("%02X ", f->data[i]);
    printf("\n");
}

/* CAN 0x101 = camera pose, 0x102 = tone command. */
static void poll_can(robot_t *r)
{
    can_frame_t f;
    r->new_pose_sample = false;
    if (mcp2515_read_message(&f)) {
        ++r->rx_frames;
        bool verbose = r->state == CAN_MONITOR || r->state == DONE;  /* during a run it would bury the control lines */
        if (verbose) print_can_frame(&f);
        if (lp_unpack(&f, &r->pose)) {
            ++r->rx_pose_frames;
            r->have_pose = true;
            r->last_can_rx = get_absolute_time();
            if (!r->have_sequence || r->pose.seq != r->last_sequence) {
                r->last_sequence = r->pose.seq;
                r->have_sequence = true;
                r->last_sequence_progress = r->last_can_rx;
                r->new_pose_sample = true;
                if ((r->pose.status & (LP_STATUS_VALID | LP_STATUS_FRESH)) == (LP_STATUS_VALID | LP_STATUS_FRESH)) {
                    /* correct the estimate at the instant the camera saw the robot */
                    int age = lp_age_ms(r->pose.status);
                    r->last_age_ms = (age >= 0 ? age : ROUTE_CAMERA_LATENCY_MS) + ROUTE_CAN_RX_DELAY_MS;
                    r->last_cam_ms = to_ms_since_boot(r->last_can_rx);
                    pose_est_camera(&r->est, &lap_est_params, r->last_cam_ms - (uint32_t)r->last_age_ms,
                                    r->pose.x_mm, r->pose.y_mm, r->pose.angle_ddeg * DDEG_TO_RAD);
                }
            }
            if (verbose)
                printf("RX POSE x=%d mm y=%d mm angle=%.1f deg status=0x%02X seq=%u\n", r->pose.x_mm, r->pose.y_mm,
                       r->pose.angle_ddeg / 10.0f, r->pose.status, r->pose.seq);
        } else {
            uint8_t field, seq;
            int snr;
            float amp;
            if (audio_unpack(&f, &field, &snr, &amp, &seq) && (!r->have_audio_seq || seq != r->last_audio_seq)) {
                r->have_audio_seq = true;
                r->last_audio_seq = seq;
                if (field == START_TONE_FIELD && (r->state == CAN_MONITOR || r->state == DONE)) {
                    r->tone_start = true;      /* idle: the tone acts like pressing B (not a white/black command) */
                    printf("AUDIO CMD field=%u snr=%d dB seq=%u -> START (same as B)\n", field, snr, seq);
                } else {
                    if (field == SOUND_WHITE_FIELD) r->audio_dir = -1;
                    else if (field == SOUND_BLACK_FIELD) r->audio_dir = +1;
                    printf("AUDIO CMD field=%u snr=%d dB amp=%.2f seq=%u -> %s\n", field, snr, amp, seq,
                           field == SOUND_WHITE_FIELD ? "go to WHITE" : field == SOUND_BLACK_FIELD ? "go to BLACK" : "unknown field, ignored");
                }
            }
        }
    }
    int64_t can_age = absolute_time_diff_us(r->last_can_rx, r->now);
    int64_t seq_age = absolute_time_diff_us(r->last_sequence_progress, r->now);
    r->pose_fresh = r->have_pose && r->have_sequence &&
                    can_age < ROUTE_CAN_TIMEOUT_MS * 1000 && seq_age < ROUTE_SEQUENCE_TIMEOUT_MS * 1000 &&
                    (r->pose.status & (LP_STATUS_VALID | LP_STATUS_FRESH)) == (LP_STATUS_VALID | LP_STATUS_FRESH);
}

int main(void)
{
    stdio_init_all();
    motors_init();
    motors_set_speeds(0, 0);
    sleep_ms(1500);
    printf("\nZumo 2040 route follower | route P14 -> P1 -> ... -> P14, then gray field and tones\n");

    mcp2515_init();
    uint8_t canstat = mcp2515_read_register(MCP2515_CANSTAT);
    printf("MCP2515 CANSTAT after reset=0x%02X (0x80 = SPI OK)\n", canstat);
    if ((canstat & MCP2515_MODE_MASK) != MCP2515_MODE_CONFIG ||
        !mcp2515_set_bitrate_500kbps_8mhz() || !mcp2515_set_mode(MCP2515_MODE_NORMAL)) {
        printf("MCP2515 setup failed; check SPI wiring, CS, power. Motors remain stopped.\n");
        while (true) { motors_set_speeds(0, 0); sleep_ms(100); }
    }

    robot_t *r = &R;
    r->state = CAN_MONITOR;
    r->last_stop_reason = "none yet";
    r->now = get_absolute_time();
    r->last_can_rx = r->last_sequence_progress = r->last_report = r->now;
    r->encoders_ready = encoders_init();
    printf("Wheel encoders: %s (MCP2515 INT must be disconnected from GP12)\n", r->encoders_ready ? "ready" : "initialization failed");
    if (!lap_init(r)) {
        printf("Path generation failed (too many points); motors remain stopped.\n");
        while (true) { motors_set_speeds(0, 0); sleep_ms(100); }
    }
    printf("Path: %d points, %.0f mm long.\n", r->path.count, r->path.length);
    sound_init(r);
    sampler_start();                       /* core 1: gray sensors */
    /* Start button = A. Button B is the flash chip-select (BOOTSEL): reading it disconnects the flash
     * for ~2 us, and core 1 (sampler.c) runs from flash, so reading B every loop crashed core 1 at
     * random, sometimes while it held the sampler lock, which then froze core 0 too. No button C:
     * GPIO0 is the MCP2515 MISO line. */
    button button_a = BUTTON_INIT(button_a_is_pressed);
    printf("Console ready: press H for help.\n");

    while (true) {
        uint32_t t0 = time_us_32();
        r->now = get_absolute_time();
        poll_encoders(r);
        poll_can(r);
        bool button = button_check(&button_a) == 1;
        console_poll(r, &button);

        if (r->start_request && (r->state == CAN_MONITOR || r->state == DONE || r->state == SOUND))
            lap_request_start(r);
        lap_step(r);
        transfer_step(r);
        sound_step(r);
        if (r->state == DONE) drive_stop(&r->drive);
        console_status(r);

        perf_loop_sample(time_us_32() - t0);
        busy_wait_ms(ROUTE_LOOP_PERIOD_MS);   /* see sampler.c: no sleep_ms while core 1 runs */
    }
}
