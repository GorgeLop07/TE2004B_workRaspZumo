/* Host unit tests of the tone detector (dsp/dsp_runtime.c, the same source that runs on the Pico 2 W core 1).
 * UT-05 Goertzel block: amplitude of a known tone
 * UT-06 detector: tone 1000 Hz -> field 1, 1300 Hz -> field 2, noise only -> nothing, both tones -> rejected */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "dsp_runtime.h"
#include "dsp_coeffs.h"

static int fails;
#define CHECK(name, cond, ...) do { int ok_ = (cond); printf("  [%s] %s: ", ok_ ? "PASS" : "FAIL", name); printf(__VA_ARGS__); printf("\n"); if (!ok_) ++fails; } while (0)

static float noise(float sigma) {  /* approx. gaussian: sum of 12 uniforms */
    float s = 0; for (int i = 0; i < 12; ++i) s += rand() / (float)RAND_MAX; return (s - 6.0f) * sigma;
}

/* Runs `blocks` 40 ms blocks of tone amplitudes a1 (1000 Hz) and a2 (1300 Hz) plus noise. Returns accepted field or 0. */
static int run(dsp_pipeline_t *p, dsp_detector_t *d, float a1, float a2, float sigma, int blocks, int *events, float *mag_out)
{
    static double ph1, ph2;
    int field = 0; *events = 0;
    for (int n = 0; n < blocks * DSP_GOERTZEL_N; ++n) {
        float x = a1 * sinf((float)ph1) + a2 * sinf((float)ph2) + noise(sigma) + 0.2f;   /* +0.2 DC offset */
        ph1 += 2 * M_PI * 1000.0 / DSP_FS_HZ; ph2 += 2 * M_PI * 1300.0 / DSP_FS_HZ;
        if (!dsp_pipeline_push(p, x)) continue;
        dsp_event_t ev;
        if (dsp_det_update(d, &p->blk[DSP_CHAIN_FIR], &ev)) { field = ev.field; ++*events; if (mag_out) *mag_out = ev.mag; }
    }
    return field;
}

int main(void)
{
    srand(7);
    dsp_global_init();
    puts("UT-05 Goertzel amplitude (FIR chain, 0.20 amplitude 1000 Hz tone, 0.2 DC offset)");
    static dsp_pipeline_t p; static dsp_detector_t d;
    dsp_pipeline_init(&p);
    for (int i = 0; i < DSP_NCHAINS; ++i) (void)i;
    dsp_det_init(&d);
    int ev; float mag = 0;
    run(&p, &d, 0, 0, 0.005f, DSP_CAL_BLOCKS + 25, &ev, 0);              /* warm-up + calibration with quiet noise */
    CHECK("calibrated", dsp_det_calibrated(&d), "thresholds %.4f @1000 Hz, %.4f @1300 Hz", d.thr[0], d.thr[1]);

    float a = 0.20f;
    run(&p, &d, a, 0, 0.005f, 3, &ev, 0);
    float measured = p.blk[DSP_CHAIN_FIR].mag[0];
    CHECK("amplitude", fabsf(measured - a) / a < 0.10f, "measured %.4f for true %.2f (error %.1f %%, limit 10 %%)", measured, a, 100 * (measured - a) / a);

    puts("UT-06 tone detector decision");
    struct { const char *name; float a1, a2, sigma; int want; } T[] = {
        { "1000 Hz tone", 0.20f, 0.0f, 0.005f, 1 },
        { "1300 Hz tone", 0.0f, 0.20f, 0.005f, 2 },
        { "1000 Hz in noise (sigma 0.05)", 0.20f, 0.0f, 0.05f, 1 },
        { "1300 Hz in noise (sigma 0.05)", 0.0f, 0.20f, 0.05f, 2 },
        { "noise only", 0.0f, 0.0f, 0.05f, 0 },
        { "both tones together", 0.20f, 0.20f, 0.005f, 0 },
    };
    for (unsigned i = 0; i < sizeof T / sizeof T[0]; ++i) {
        dsp_pipeline_init(&p); dsp_det_init(&d);
        run(&p, &d, 0, 0, T[i].sigma, DSP_CAL_BLOCKS + 25, &ev, 0);      /* calibrate with the same noise */
        int f = run(&p, &d, T[i].a1, T[i].a2, T[i].sigma, 8, &ev, &mag);
        CHECK(T[i].name, f == T[i].want && (T[i].want == 0 ? ev == 0 : ev >= 1), "detected field %d (expected %d), events=%d", f, T[i].want, ev);
    }
    printf("\n%s (%d failing checks)\n", fails ? "SOME TESTS FAILED" : "ALL TESTS PASSED", fails);
    return fails != 0;
}
