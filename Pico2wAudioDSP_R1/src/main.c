/* Revision 1 del modulo DSP (Pico 2 W + MAX4466)
 *   REQ-AUD-02  muestreo determinista (ADC por hardware + DMA)
 *   REQ-AUD-01  mapeo de tonos (separacion >= 150 Hz, k entero)
 *   REQ-AUD-07  Goertzel por bloque con ventana Hann
 *   REQ-AUD-09  FFT de diagnostico (1024 puntos) con visualizacion en la PC
 * Sin ruido inyectado y sin filtros FIR/IIR (fases siguientes).
 *
 * Monitor serial (115200 / USB CDC):  h ayuda | m espectro continuo on/off |
 *   s un espectro | c calibrar umbrales | v bloques Goertzel | k tabla de tonos */
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "hardware/clocks.h"
#include "audio_input.h"
#include "tone_goertzel.h"
#include "fft.h"

#ifndef MIC_GPIO
#define MIC_GPIO 26           /* ADC0 = GP26. GP29 no sale al header de la Pico 2 W */
#endif
#define SAMPLE_CHUNK   256
#define SPEC_PERIOD_US 250000

static void rep(const char *f, ...) { va_list a; va_start(a, f); vprintf(f, a); va_end(a); }

static float hist[R1_FFT_N];     /* ultimas 1024 muestras (ventana deslizante) */
static uint32_t hist_pos = 0;
static float fftin[R1_FFT_N], spec[R1_FFT_BINS];

static void send_spectrum(void) {
    for (int i = 0; i < R1_FFT_N; i++) fftin[i] = hist[(hist_pos + i) & (R1_FFT_N - 1)];   /* mas antigua -> mas nueva */
    uint64_t t0 = time_us_64();
    r1_fft_dbfs(fftin, spec);
    uint32_t us = (uint32_t)(time_us_64() - t0);
    printf("SPEC,%d,%d,%u", DSP_FS_HZ, R1_FFT_N, (unsigned)us);
    for (int k = 0; k < R1_FFT_BINS; k++) { int v = (int)lroundf(spec[k] * 10.0f); printf(",%d", v < -1400 ? -1400 : v); }   /* decimas de dBFS */
    printf("\n");
}

static void print_tones(void) {
    printf("Fs=%d Hz  N=%d (bloque %d ms)  resolucion Goertzel=%.1f Hz | FFT %d pts, resolucion %.3f Hz\n",
           DSP_FS_HZ, R1_N, 1000 * R1_N / DSP_FS_HZ, (float)DSP_FS_HZ / R1_N, R1_FFT_N, (float)DSP_FS_HZ / R1_FFT_N);
    bool ok = r1_tones_init(rep);
    printf("Mapeo de tonos: %s\n", ok ? "OK (separacion >= 150 Hz, k entero)" : "REVISAR (ver arriba)");
}

int main(void) {
    stdio_init_all();
    sleep_ms(3000);
    printf("\n--- Revision 1: adquisicion + Goertzel + FFT (MAX4466 en GP%d, sin filtros ni ruido) ---\n", MIC_GPIO);
    print_tones();
    r1_fft_init();
    audio_input_init(MIC_GPIO, DSP_FS_HZ);
    printf("Escribe 'h' para ver los comandos.\n");

    r1_goertzel_t gz; r1_goertzel_reset(&gz);
    r1_detector_t det; r1_det_init(&det);
    bool verbose = false, stream = false, spec_once = false;

    uint16_t raw[SAMPLE_CHUNK];
    uint64_t t_rep = time_us_64(), t_spec = t_rep, t_blk = 0, busy_us = 0;
    uint32_t n_rep = 0, clip = 0, blocks = 0; double sum_adc = 0;
    uint16_t adc_min = 4095, adc_max = 0; uint32_t blk_dt_min = ~0u, blk_dt_max = 0, backlog_max = 0;

    while (true) {
        int ch = getchar_timeout_us(0);
        if (ch != PICO_ERROR_TIMEOUT) {
            switch (ch) {
                case 'm': stream = !stream; printf("Espectro continuo: %s\n", stream ? "ON (usa host/spectrum_viewer.py)" : "OFF"); break;
                case 's': spec_once = true; break;
                case 'c': r1_det_init(&det);
                          printf("[CAL] midiendo el ruido ambiente %d ms: haz silencio\n", R1_CAL_BLOCKS * 1000 * R1_N / DSP_FS_HZ); break;
                case 'v': verbose = !verbose; break;
                case 'k': print_tones(); break;
                default:  printf("m espectro continuo | s un espectro | c calibrar | v bloques | k tonos\n");
            }
        }

        uint32_t bl = audio_input_backlog(); if (bl > backlog_max) backlog_max = bl;
        uint32_t n = audio_input_pull(raw, SAMPLE_CHUNK);
        if (n) {
            uint64_t t0 = time_us_64();
            for (uint32_t k = 0; k < n; k++) {
                sum_adc += raw[k]; if (raw[k] < adc_min) adc_min = raw[k]; if (raw[k] > adc_max) adc_max = raw[k];
                if (raw[k] <= 4 || raw[k] >= 4091) clip++;
                float x = ((float)raw[k] - 2048.0f) * (1.0f / 2048.0f);
                hist[hist_pos] = x; hist_pos = (hist_pos + 1) & (R1_FFT_N - 1);
                if (!r1_goertzel_push(&gz, x)) continue;

                blocks++;
                uint64_t now = time_us_64();
                if (t_blk) { uint32_t dt = (uint32_t)(now - t_blk); if (dt < blk_dt_min) blk_dt_min = dt; if (dt > blk_dt_max) blk_dt_max = dt; }
                t_blk = now;
                const r1_block_t *b = &gz.out;

                r1_det_event_t ev = r1_det_update(&det, b);
                if (ev == R1_DET_CAL_DONE)
                    printf("[CAL] listo. Umbrales: %.4f @ %.0f Hz | %.4f @ %.0f Hz\n", det.thr[0], r1_tone_hz(0), det.thr[1], r1_tone_hz(1));
                else if (ev == R1_DET_CHANGED) {
                    if (det.shown) printf("TONO campo %d (%.0f Hz)  amp=%.3f (%.1f dBFS)\n", det.shown, r1_tone_hz(det.shown - 1), b->mag[det.shown - 1], 20 * log10f(b->mag[det.shown - 1] + 1e-9f));
                    else printf("(silencio)\n");
                }
                if (ev == R1_DET_CALIBRATING || ev == R1_DET_CAL_DONE) continue;
                if (verbose) printf("  blk %lu: A%.0f=%.4f A%.0f=%.4f  rms=%.4f  dc=%+.4f\n", (unsigned long)blocks, r1_tone_hz(0), b->mag[0], r1_tone_hz(1), b->mag[1], b->rms, b->mean);
            }
            busy_us += time_us_64() - t0; n_rep += n;
        }

        uint64_t now = time_us_64();
        if (spec_once || (stream && now - t_spec >= SPEC_PERIOD_US)) { send_spectrum(); spec_once = false; t_spec = now; }

        if (now - t_rep >= 1000000) {
            float secs = (now - t_rep) / 1e6f;
            printf("[AUD] fs=%.2f Hz  CPU=%.1f%%  overruns=%lu  cola_max=%lu/%d  bloque=%.2f..%.2f ms  DC=%.0f cnt  pp=%d cnt  clip=%lu\n",
                   n_rep / secs, 100.0f * busy_us / (now - t_rep), (unsigned long)audio_input_overruns(), (unsigned long)backlog_max, AUDIO_RING_SAMPLES,
                   blk_dt_min == ~0u ? 0.0f : blk_dt_min / 1000.0f, blk_dt_max / 1000.0f, n_rep ? sum_adc / n_rep : 0.0, adc_max >= adc_min ? adc_max - adc_min : 0, (unsigned long)clip);
            t_rep = now; busy_us = 0; n_rep = 0; clip = 0; sum_adc = 0; adc_min = 4095; adc_max = 0; blk_dt_min = ~0u; blk_dt_max = 0; backlog_max = 0;
        }
    }
}
