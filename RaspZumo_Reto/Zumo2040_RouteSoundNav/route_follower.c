/* Zumo 2040 route follower on FreeRTOS SMP (both RP2040 cores).
 *
 *   Task      Core  Prio  Period   Job
 *   Can        0     5    5 ms     only owner of the SPI/MCP2515: drains RX, sends TX requests
 *   Control    0     4    10 ms    encoders, pose estimate, state machine, pure pursuit, motors, keys
 *   Gray       1     3    20 ms    five reflectance sensors (blocking read, interrupts off up to 5 ms)
 *   Locate     1     2    50 ms    camera-less localization: particle filter, encoders + gyro + gray map (key L)
 *   Monitor    1     1    1 s      status line, log lines, CPU per task (USB printing lives here)
 *
 * Priorities are rate-monotonic (shorter period, higher priority). Control and Can share core 0 with
 * the motors, encoders and SPI; the sensor read, which disables interrupts, is isolated on core 1.
 *   Can -> Control:   pose mailbox (queue of 1, overwrite), tone FIFO queue
 *   Control -> Can:   TX FIFO queue
 *   Gray <-> Control: mutex around the latest sample
 *   Control -> Locate: odometry FIFO queue, start/stop mailbox; Locate -> Control: pose mailbox
 *   Control -> Monitor: status mailbox, log FIFO queue, binary semaphore for the task table
 */
#include <stdio.h>
#include "pico/stdlib.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "button.h"
#include "motors.h"
#include "mcp2515.h"
#include "audio_can.h"
#include "encoders.h"
#include "robot.h"
#include "sampler.h"
#include "can_task.h"
#include "monitor.h"
#include "perf.h"
#include "beep.h"
#include "survey.h"
#include "gyro.h"
#include "locate_task.h"
#include "flightlog.h"

#define PRIO_CAN      (tskIDLE_PRIORITY + 5)
#define PRIO_CONTROL  (tskIDLE_PRIORITY + 4)
#define PRIO_GRAY     (tskIDLE_PRIORITY + 3)
#define PRIO_LOCATE   (tskIDLE_PRIORITY + 2)
#define PRIO_MONITOR  (tskIDLE_PRIORITY + 1)
#define CORE0         (1u << 0)
#define CORE1         (1u << 1)

static robot_t R;   /* ~150 KB: runlog + two paths; static so it is not on a task stack */

static void poll_encoders(robot_t *r)
{
    int32_t l, rr;
    r->pass_dl = r->pass_dr = 0;
    if (!r->encoders_ready || !encoders_read(&l, &rr)) return;
    if (r->encoder_baseline) {
        int32_t dl = l - r->enc_last_l, dr = rr - r->enc_last_r;
        r->pass_dl = dl;
        r->pass_dr = dr;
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

/* Gyro rate -> heading change of this pass. The bias is re-estimated whenever the robot is still
 * (motors off and no encoder ticks for GYRO_STILL_MS). */
static void poll_gyro(robot_t *r)
{
    uint32_t now_us = time_us_32();
    float dt = (now_us - r->gyro_last_us) * 1e-6f;
    r->gyro_last_us = now_us;
    r->gyro_dth = 0.0f;
    float z;
    if (!r->gyro_ok || !gyro_read_dps(&z) || dt <= 0.0f || dt > 0.1f) return;
    uint32_t now_ms = to_ms_since_boot(r->now);
    bool still = r->pass_dl == 0 && r->pass_dr == 0 && r->drive.cmd_l == 0 && r->drive.cmd_r == 0;
    if (!still) r->still_since_ms = now_ms;
    else if (now_ms - r->still_since_ms > GYRO_STILL_MS) r->gyro_bias_dps += 0.02f * (z - r->gyro_bias_dps);
    r->gyro_dth = (z - r->gyro_bias_dps) * dt * (PI_F / 180.0f);
}

/* Flight recorder: one track record every FLIGHT_TRACK_MS while the robot is doing something. */
static void flight_tick(robot_t *r)
{
    static uint32_t last_ms;
    uint32_t now_ms = to_ms_since_boot(r->now);
    if (r->state != RUNNING && r->state != PAUSED_DATA_LOSS && r->state != SOUND) return;
    if (now_ms - last_ms < FLIGHT_TRACK_MS) return;
    last_ms = now_ms;
    float x, y, th;
    robot_pose(r, &x, &y, &th);
    int32_t age = (int32_t)(now_ms - r->last_cam_ms) + r->last_age_ms;
    gray_sample_t g;
    float gray = 0.0f;
    if (sampler_latest(&g)) {
        for (int j = 0; j < GRAY_SENSOR_COUNT; ++j) gray += (float)g.us[j];
        gray /= GRAY_SENSOR_COUNT;
    }
    flight_rec_t rec = {
        .t_ms = now_ms, .x = (int16_t)lroundf(x), .y = (int16_t)lroundf(y),
        .th_ddeg = (int16_t)lroundf(wrap_rad(th) * (1800.0f / PI_F)),
        .cam_x = r->pose.x_mm, .cam_y = r->pose.y_mm, .cam_th_ddeg = r->pose.angle_ddeg,
        .cam_age_ms = (r->last_cam_ms == 0 || age < 0 || age > 65534) ? 65535 : (uint16_t)age,
        .spread_mm = r->blind && r->loc.valid ? (uint16_t)fminf(r->loc.spread_mm, 65535.0f) : 0,
        .gray_us = (uint16_t)lroundf(gray), .state = (uint8_t)r->state,
        .flags = (r->blind ? FLIGHT_F_BLIND : 0) | (r->blind_gray ? FLIGHT_F_GRAYMAP : 0) |
                 (r->state != SOUND && r->phase == PHASE_CENTER ? FLIGHT_F_CENTRE : 0) |
                 (r->state == SOUND && r->nav.active ? FLIGHT_F_NAV : 0) |
                 (r->nav_field == 1 ? FLIGHT_F_WHITE : 0),
    };
    flight_track_add(&rec);
}

/* Blind mode: hand this pass's motion to the Locate task (core 1) and take its newest estimate. */
static void feed_locate(robot_t *r)
{
    if (!r->blind) return;
    float dl = r->pass_dl * ROUTE_EST_MM_PER_TICK, dr = r->pass_dr * ROUTE_EST_MM_PER_TICK;
    bool pivot = (dl < 0.0f) != (dr < 0.0f) && dl != 0.0f && dr != 0.0f;
    float enc_dth = (dr - dl) / (pivot ? LOC_PIVOT_TRACK_MM : ROUTE_EST_TRACK_MM);
    /* turning in place does not translate the robot: (dl + dr) / 2 is not zero only because one motor is
     * weaker (test 1: the estimate jumped 50 mm during the pivot at the centre) */
    loc_odom_t o = { .ds_mm = pivot ? 0.0f : 0.5f * (dl + dr), .dth_rad = r->gyro_ok ? r->gyro_dth : enc_dth,
                     .pivot = pivot, .gyro = r->gyro_ok };
    r->gyro_total_rad += r->gyro_dth;
    r->odo_total_rad += enc_dth;
    if (o.ds_mm != 0.0f || o.dth_rad != 0.0f) xQueueSend(loc_odom_queue, &o, 0);
    xQueueReceive(loc_pose_mailbox, &r->loc, 0);
}

/* Pose (mailbox: newest only) and tone commands (FIFO: every one) from the CAN task. */
static void poll_can(robot_t *r)
{
    r->new_pose_sample = false;
    bool verbose = r->state == CAN_MONITOR || r->state == DONE;  /* during a run it would bury the control lines */
    pose_msg_t m;
    if (xQueueReceive(can_pose_mailbox, &m, 0) == pdTRUE) {
        ++r->rx_frames;
        ++r->rx_pose_frames;
        r->pose = m.pose;
        r->have_pose = true;
        r->last_can_rx = from_us_since_boot(m.rx_us);
        if (!r->have_sequence || r->pose.seq != r->last_sequence) {
            r->last_sequence = r->pose.seq;
            r->have_sequence = true;
            r->last_sequence_progress = r->last_can_rx;
            r->new_pose_sample = true;
            if ((r->pose.status & (LP_STATUS_VALID | LP_STATUS_FRESH)) == (LP_STATUS_VALID | LP_STATUS_FRESH)) {
                /* correct the estimate at the instant the camera saw the robot */
                int age = lp_age_ms(r->pose.status);
                r->last_age_ms = (age >= 0 ? age : ROUTE_CAMERA_LATENCY_MS) + ROUTE_CAN_RX_DELAY_MS + ROUTE_CAMERA_AGE_BIAS_MS;
                r->last_cam_ms = to_ms_since_boot(r->last_can_rx);
                pose_est_camera(&r->est, &lap_est_params, r->last_cam_ms - (uint32_t)r->last_age_ms,
                                r->pose.x_mm, r->pose.y_mm, r->pose.angle_ddeg * DDEG_TO_RAD);
            }
        }
        if (verbose)
            log_printf("RX POSE x=%d mm y=%d mm angle=%.1f deg status=0x%02X age=%d ms seq=%u\n", r->pose.x_mm,
                       r->pose.y_mm, r->pose.angle_ddeg / 10.0f, r->pose.status, lp_age_ms(r->pose.status), r->pose.seq);
    }

    can_frame_t f;
    while (xQueueReceive(can_audio_queue, &f, 0) == pdTRUE) {
        ++r->rx_frames;
        uint8_t field, seq;
        int snr;
        float amp;
        if (!audio_unpack(&f, &field, &snr, &amp, &seq) || (r->have_audio_seq && seq == r->last_audio_seq)) continue;
        r->have_audio_seq = true;
        r->last_audio_seq = seq;
        if (field == START_TONE_FIELD && (r->state == CAN_MONITOR || r->state == DONE)) {
            r->tone_start = true;      /* idle: the tone acts like pressing B (not a white/black command) */
            log_printf("AUDIO CMD field=%u snr=%d dB seq=%u -> START (same as B)\n", field, snr, seq);
        } else {
            if (field == SOUND_WHITE_FIELD) r->audio_dir = -1;
            else if (field == SOUND_BLACK_FIELD) r->audio_dir = +1;
            r->tone_field = field;     /* point mode: served by sound_mode.c (target_step) */
            r->tone_new = true;
            log_printf("AUDIO CMD field=%u snr=%d dB amp=%.2f seq=%u -> %s\n", field, snr, amp, seq,
                       field == SOUND_WHITE_FIELD ? "go to WHITE" : field == SOUND_BLACK_FIELD ? "go to BLACK" : "unknown field, ignored");
        }
    }

    int64_t can_age = absolute_time_diff_us(r->last_can_rx, r->now);
    int64_t seq_age = absolute_time_diff_us(r->last_sequence_progress, r->now);
    r->pose_fresh = r->have_pose && r->have_sequence &&
                    can_age < ROUTE_CAN_TIMEOUT_MS * 1000 && seq_age < ROUTE_SEQUENCE_TIMEOUT_MS * 1000 &&
                    (r->pose.status & (LP_STATUS_VALID | LP_STATUS_FRESH)) == (LP_STATUS_VALID | LP_STATUS_FRESH);
}

/* The former 10 ms super-loop, now a periodic task: vTaskDelayUntil blocks (frees core 0 for the
 * CAN task) and keeps the period fixed whatever the pass took. */
static void control_task(void *params)
{
    (void)params;
    robot_t *r = &R;
    /* Start button = A. Button B is the flash chip-select (BOOTSEL): reading it disconnects the flash
     * for ~2 us while the other core may be executing from flash. No button C: GPIO0 is the MCP2515 MISO. */
    button button_a = BUTTON_INIT(button_a_is_pressed);
    TickType_t last_wake = xTaskGetTickCount();
    uint32_t prev_start = time_us_32();

    while (true) {
        uint32_t t0 = time_us_32();
        perf_period_sample(t0 - prev_start);
        prev_start = t0;

        r->now = get_absolute_time();
        poll_encoders(r);
        poll_gyro(r);
        feed_locate(r);
        poll_can(r);
        bool button = button_check(&button_a) == 1;
        if (button && survey_active()) { survey_button(r); button = false; }   /* survey: A saves a point */
        console_poll(r, &button);
        survey_step(r);

        if (r->start_request && (r->state == CAN_MONITOR || r->state == DONE || r->state == SOUND))
            lap_request_start(r);
        lap_step(r);
        transfer_step(r);
        sound_step(r);
        graymap_step(r);
        blind_report(r);
        flight_tick(r);
        if (r->state == DONE) drive_stop(&r->drive);
        console_publish_status(r);
        beep_update(to_ms_since_boot(r->now));

        perf_loop_sample(time_us_32() - t0);
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(ROUTE_LOOP_PERIOD_MS));
    }
}

static void halt(const char *why)
{
    printf("%s Motors remain stopped.\n", why);
    while (true) { motors_set_speeds(0, 0); sleep_ms(100); }
}

static TaskHandle_t create_task(TaskFunction_t fn, const char *name, uint32_t stack_words,
                                UBaseType_t prio, UBaseType_t core_mask)
{
    TaskHandle_t h = NULL;
    if (xTaskCreate(fn, name, stack_words, NULL, prio, &h) != pdPASS) halt("Task creation failed (heap).");
    vTaskCoreAffinitySet(h, core_mask);
    return h;
}

int main(void)
{
    stdio_init_all();
    motors_init();
    motors_set_speeds(0, 0);
    beep_init();
    sleep_ms(1500);
    printf("\nZumo 2040 route follower | FreeRTOS %s SMP, %d cores | route P14 -> P1 -> ... -> P14\n",
           tskKERNEL_VERSION_NUMBER, configNUMBER_OF_CORES);

    /* The CAN module sometimes has no power yet right after flashing (or after a loose contact): retry
     * instead of halting, with a low beep every try so the problem is audible without the USB cable. */
    uint8_t canstat;
    for (int attempt = 1;; ++attempt) {
        mcp2515_init();
        canstat = mcp2515_read_register(MCP2515_CANSTAT);
        printf("MCP2515 CANSTAT after reset=0x%02X (0x80 = SPI OK)%s\n", canstat, attempt > 1 ? " (retry)" : "");
        if ((canstat & MCP2515_MODE_MASK) == MCP2515_MODE_CONFIG) break;
        printf("MCP2515 not answering on SPI: check its power (Zumo switch ON), SPI wiring and CS. Retrying...\n");
        beep(BEEP_FAIL);
        for (int i = 0; i < 100; ++i) { beep_update(to_ms_since_boot(get_absolute_time())); sleep_ms(10); }
    }
    if (!mcp2515_set_bitrate_500kbps_8mhz())
        halt("MCP2515 bit timing failed (CNF1-3 read back different from what was written).");
    printf("MCP2515 bit timing written and read back: 500 kbps, 8 TQ, sample point 62.5%%\n");
    if (!mcp2515_set_mode(MCP2515_MODE_NORMAL)) halt("MCP2515 did not enter normal mode.");

    robot_t *r = &R;
    r->state = CAN_MONITOR;
    r->last_stop_reason = "none yet";
    r->now = get_absolute_time();
    r->last_can_rx = r->last_sequence_progress = r->last_report = r->now;
    r->encoders_ready = encoders_init();
    printf("Wheel encoders: %s (MCP2515 INT must be disconnected from GP12)\n", r->encoders_ready ? "ready" : "initialization failed");
    if (!lap_init(r)) halt("Path generation failed (too many points).");
    printf("Path: %d points, %.0f mm long (%s).\n", r->path.count, r->path.length,
           lap_path_kind());
    sound_init(r);

    r->gyro_ok = gyro_init();
    if (r->gyro_ok) {                      /* starting bias: 0.5 s still at boot */
        float sum = 0.0f, z;
        int n = 0;
        for (int i = 0; i < 100; ++i) { if (gyro_read_dps(&z)) { sum += z; ++n; } sleep_ms(5); }
        r->gyro_bias_dps = n ? sum / n : 0.0f;
    }
    r->gyro_last_us = time_us_32();
    printf("Gyro (LSM6DSO): %s, bias %.2f deg/s\n", r->gyro_ok ? "ready" : "NOT FOUND (blind mode uses the encoders for heading)",
           (double)r->gyro_bias_dps);
    sampler_init();
    locate_init();
    can_task_init();
    monitor_init();
    flight_init();
    create_task(can_task,     "Can",     768,  PRIO_CAN,     CORE0);
    create_task(control_task, "Control", 2048, PRIO_CONTROL, CORE0);
    create_task(gray_task,    "Gray",    512,  PRIO_GRAY,    CORE1);
    create_task(locate_task,  "Locate",  768,  PRIO_LOCATE,  CORE1);
    create_task(monitor_task, "Monitor", 1024, PRIO_MONITOR, CORE1);
    printf("Tasks: Can (core 0, prio 5, 5 ms) | Control (core 0, prio 4, 10 ms) | Gray (core 1, prio 3, 20 ms) | "
           "Locate (core 1, prio 2, 50 ms) | Monitor (core 1, prio 1, 1 s). Press H for help, T for the task table.\n");

    vTaskStartScheduler();
    halt("Scheduler returned.");
}

/* Hooks: stop the motors first, then report. */
void vApplicationStackOverflowHook(TaskHandle_t task, char *name)
{
    (void)task;
    motors_set_speeds(0, 0);
    printf("STACK OVERFLOW in task %s: motors stopped.\n", name);
    taskDISABLE_INTERRUPTS();
    while (true) { }
}

void vApplicationMallocFailedHook(void)
{
    motors_set_speeds(0, 0);
    printf("FreeRTOS heap exhausted: motors stopped.\n");
    taskDISABLE_INTERRUPTS();
    while (true) { }
}
