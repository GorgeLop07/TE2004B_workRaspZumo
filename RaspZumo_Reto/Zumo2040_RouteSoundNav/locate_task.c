#include "locate_task.h"
#include "task.h"
#include "pico/stdlib.h"
#include "localize.h"
#include "sampler.h"
#include "route_config.h"

QueueHandle_t loc_odom_queue;
QueueHandle_t loc_cmd_mailbox;
QueueHandle_t loc_pose_mailbox;

static pf_t pf;                  /* ~2.4 KB: static, not on the task stack */

void locate_init(void)
{
    loc_odom_queue = xQueueCreate(32, sizeof(loc_odom_t));        /* 320 ms of control passes */
    loc_cmd_mailbox = xQueueCreate(1, sizeof(loc_cmd_t));
    loc_pose_mailbox = xQueueCreate(1, sizeof(loc_pose_t));
    configASSERT(loc_odom_queue && loc_cmd_mailbox && loc_pose_mailbox);
}

void locate_task(void *params)
{
    (void)params;
    static const float lat[5] = GRAY_SENSOR_LAT_MM, off[5] = GRAY_SENSOR_OFFSET_US;
    pf_params_t enc = { .jitter_mm = LOC_JITTER_MM, .fwd_mm = GRAY_SENSOR_FORWARD_MM, .lat_mm = lat, .off_us = off, .ds_k = LOC_DS_K,
                        .ds_min_mm = LOC_DS_MIN_MM, .drive_th_k = LOC_DRIVE_TH_K, .th_per_mm = LOC_TH_PER_MM,
                        .pivot_th_k = LOC_PIVOT_TH_K, .meas_min_us = LOC_MEAS_MIN_US, .meas_k = LOC_MEAS_K,
                        .temper = LOC_TEMPER };
    pf_params_t gyr = enc;                    /* heading from the gyro: much less heading noise */
    gyr.drive_th_k = gyr.pivot_th_k = LOC_GYRO_TH_K;
    gyr.th_per_mm = LOC_GYRO_TH_PER_MM;

    loc_pose_t out = {0};
    bool active = false, use_gray = true;
    uint32_t last_seq = 0, pass = 0;
    TickType_t last_wake = xTaskGetTickCount();
    while (true) {
        loc_cmd_t cmd;
        if (xQueueReceive(loc_cmd_mailbox, &cmd, 0) == pdTRUE) {
            active = cmd.active;
            use_gray = cmd.use_gray;
            xQueueReset(loc_odom_queue);
            if (active) pf_init(&pf, time_us_32(), cmd.x, cmd.y, cmd.th, cmd.sigma_xy, cmd.sigma_th);
            out = (loc_pose_t){0};
        }
        if (active) {
            uint32_t t0 = time_us_32();
            /* odometry: one prediction for everything queued since the last pass */
            loc_odom_t o;
            float ds = 0.0f, dth = 0.0f;
            bool pivot = false, gyro = true;
            while (xQueueReceive(loc_odom_queue, &o, 0) == pdTRUE) {
                ds += o.ds_mm; dth += o.dth_rad; pivot |= o.pivot; gyro &= o.gyro;
            }
            const pf_params_t *p = gyro ? &gyr : &enc;
            pf_predict(&pf, p, ds, dth, pivot);
            /* gray: every other pass (100 ms), with a fresh sample */
            gray_sample_t g;
            if (use_gray && (++pass & 1) == 0 && sampler_latest(&g) && g.seq != last_seq) {
                last_seq = g.seq;
                pf_update(&pf, p, g.us);
            }
            pf_estimate(&pf, &out.x, &out.y, &out.th, &out.spread_mm);
            out.valid = true;
            out.ess = pf.ess;
            out.updates = pf.updates;
            out.resamples = pf.resamples;
            out.dropped = 0;
            uint32_t dt = time_us_32() - t0;
            if (dt > out.pass_max_us) out.pass_max_us = dt;
            xQueueOverwrite(loc_pose_mailbox, &out);
        }
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(LOC_PERIOD_MS));
    }
}
