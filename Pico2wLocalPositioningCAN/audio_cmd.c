#include "audio_cmd.h"
#include <math.h>
#include <stdio.h>
#include "pico/stdlib.h"
#include "mcp2515.h"
#include "audio_can.h"
#include "audio_input.h"
#include "dsp_runtime.h"
#include "dsp_coeffs.h"

/* MAX4466 on GP26 (ADC0). GP29 is VSYS/3 on the Pico 2 W, not a header pin. */
#define MIC_GPIO       26
#define SAMPLE_CHUNK   256
#define WARM_BLOCKS    20   /* 0.8 s for the DC blocker and filters to settle */
#define DECIDE_CHAIN   DSP_CHAIN_FIR

static dsp_pipeline_t pipe;
static dsp_detector_t det[DSP_NCHAINS];
static int warm = WARM_BLOCKS;
static uint8_t seq = 0;
static bool verbose = false;
static uint64_t t_report = 0;
static uint32_t n_samples = 0, events = 0;

void audio_cmd_recalibrate(void)
{
    for (int c = 0; c < DSP_NCHAINS; c++) dsp_det_init(&det[c]);
    dsp_pipeline_init(&pipe);
    warm = WARM_BLOCKS;
    audio_input_flush();
    printf("[CAL] calibrating tone detector with ambient noise (%d s, keep it quiet)...\n",
           (WARM_BLOCKS + DSP_CAL_BLOCKS) * DSP_GOERTZEL_N / DSP_FS_HZ);
}

void audio_cmd_init(void)
{
    dsp_global_init();
    audio_input_init(MIC_GPIO, DSP_FS_HZ);
    audio_cmd_recalibrate();
    t_report = time_us_64();
    printf("[AUD] tones: field 1 = %.0f Hz, field 2 = %.0f Hz -> CAN 0x%03X\n",
           dsp_tone_hz[0], dsp_tone_hz[1], AUDIO_CAN_ID);
}

void audio_cmd_toggle_verbose(void) { verbose = !verbose; printf("[AUD] verbose %s\n", verbose ? "on" : "off"); }

void audio_cmd_poll(void)
{
    uint16_t raw[SAMPLE_CHUNK];
    uint32_t n = audio_input_pull(raw, SAMPLE_CHUNK);
    for (uint32_t k = 0; k < n; k++) {
        float x = ((float)raw[k] - 2048.0f) * (1.0f / 2048.0f);
        if (!dsp_pipeline_push(&pipe, x)) continue;
        if (warm > 0) { warm--; continue; }
        for (int c = 0; c < DSP_NCHAINS; c++) {
            dsp_event_t ev;
            bool was_cal = !dsp_det_calibrated(&det[c]);
            bool hit = dsp_det_update(&det[c], &pipe.blk[c], &ev);
            if (was_cal && dsp_det_calibrated(&det[c]) && c == DECIDE_CHAIN)
                printf("[CAL] ready. Thresholds: %.4f @ %.0f Hz, %.4f @ %.0f Hz\n",
                       det[c].thr[0], dsp_tone_hz[0], det[c].thr[1], dsp_tone_hz[1]);
            if (!hit || c != DECIDE_CHAIN) continue;
            ++events;
            can_frame_t f;
            audio_pack(&f, (uint8_t)ev.field, (int)lroundf(ev.snr_db), ev.mag, ++seq);
            printf("*** TONE field %d (%.0f Hz) amp=%.3f SNR~%.1f dB -> CAN 0x%03X %s\n",
                   ev.field, dsp_tone_hz[ev.field - 1], ev.mag, ev.snr_db, AUDIO_CAN_ID,
                   mcp2515_send_message(&f) ? "sent" : "FAILED (no ACK)");
        }
        if (verbose) {
            const dsp_block_t *b = &pipe.blk[DECIDE_CHAIN];
            printf("  blk: A%.0f=%.4f A%.0f=%.4f (thr %.4f/%.4f)\n", dsp_tone_hz[0], b->mag[0],
                   dsp_tone_hz[1], b->mag[1], det[DECIDE_CHAIN].thr[0], det[DECIDE_CHAIN].thr[1]);
        }
    }
    n_samples += n;
    uint64_t now = time_us_64();
    if (now - t_report >= 10000000) {   /* health line every 10 s */
        printf("[AUD] fs=%.0f Hz overruns=%lu tones_sent=%lu\n", n_samples / ((now - t_report) / 1e6f),
               (unsigned long)audio_input_overruns(), (unsigned long)events);
        t_report = now; n_samples = 0;
    }
}
