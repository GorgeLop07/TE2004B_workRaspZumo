#include "audio_core.h"
#include <stdio.h>
#include "pico/multicore.h"
#include "pico/util/queue.h"
#include "pico/stdlib.h"
#include "audio_input.h"
#include "dsp_runtime.h"
#include "dsp_coeffs.h"

#define MIC_GPIO       26      /* ADC0; GP29 is VSYS/3 on the Pico 2 W, not a header pin */
#define SAMPLE_CHUNK   256
#define WARM_BLOCKS    20      /* 0.8 s for the DC blocker and filters to settle */
#define DECIDE_CHAIN   DSP_CHAIN_FIR

static queue_t events;                     /* core 1 -> core 0 */
static volatile bool recal_request;        /* core 0 -> core 1 */
static volatile audio_stats_t stats;

static void calibrate(dsp_pipeline_t *pipe, dsp_detector_t *det, int *warm)
{
    for (int c = 0; c < DSP_NCHAINS; c++) dsp_det_init(&det[c]);
    dsp_pipeline_init(pipe);
    *warm = WARM_BLOCKS;
    audio_input_flush();
    printf("[CAL] calibrating tone detector with ambient noise (%d s, keep it quiet)...\n",
           (WARM_BLOCKS + DSP_CAL_BLOCKS) * DSP_GOERTZEL_N / DSP_FS_HZ);
}

static void core1_main(void)
{
    static dsp_pipeline_t pipe;
    static dsp_detector_t det[DSP_NCHAINS];
    int warm;
    dsp_global_init();
    audio_input_init(MIC_GPIO, DSP_FS_HZ);
    calibrate(&pipe, det, &warm);
    printf("[AUD] tones: field 1 = %.0f Hz, field 2 = %.0f Hz\n", dsp_tone_hz[0], dsp_tone_hz[1]);

    uint16_t raw[SAMPLE_CHUNK];
    while (true) {
        if (recal_request) { recal_request = false; calibrate(&pipe, det, &warm); }
        uint32_t n = audio_input_pull(raw, SAMPLE_CHUNK);
        uint32_t t0 = time_us_32();
        for (uint32_t k = 0; k < n; k++) {
            float x = ((float)raw[k] - 2048.0f) * (1.0f / 2048.0f);
            if (!dsp_pipeline_push(&pipe, x)) continue;
            ++stats.blocks;
            if (warm > 0) { warm--; continue; }
            for (int c = 0; c < DSP_NCHAINS; c++) {
                dsp_event_t ev;
                bool was_cal = !dsp_det_calibrated(&det[c]);
                bool hit = dsp_det_update(&det[c], &pipe.blk[c], &ev);
                if (c != DECIDE_CHAIN) continue;
                if (was_cal && dsp_det_calibrated(&det[c]))
                    printf("[CAL] ready. Thresholds: %.4f @ %.0f Hz, %.4f @ %.0f Hz\n",
                           det[c].thr[0], dsp_tone_hz[0], det[c].thr[1], dsp_tone_hz[1]);
                if (!hit) continue;
                audio_event_t e = { (uint8_t)ev.field, ev.snr_db, ev.mag };
                if (!queue_try_add(&events, &e)) ++stats.dropped;
            }
        }
        uint32_t dt = time_us_32() - t0;
        if (dt > stats.chunk_max_us) stats.chunk_max_us = dt;
        busy_wait_ms(5);             /* ~40 samples arrive per 5 ms; the DMA ring holds 256 ms */
    }
}

void audio_core_start(void)
{
    queue_init(&events, sizeof(audio_event_t), 8);
    multicore_launch_core1(core1_main);
}

bool audio_core_pop_event(audio_event_t *ev) { return queue_try_remove(&events, ev); }
void audio_core_recalibrate(void) { recal_request = true; }

void audio_core_stats(audio_stats_t *out)
{
    *out = *(const audio_stats_t *)&stats;
    out->overruns = audio_input_overruns();
}
