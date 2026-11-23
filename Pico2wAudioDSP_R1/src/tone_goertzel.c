/* Goertzel y mapeo de tonos. Algoritmo segun Tan y Jiang (2013), Sec. 8.11.3 (pp. 377-383) y Programa 8.20 (p. 382). */
#include <math.h>
#include <string.h>
#include "tone_goertzel.h"

#define TWO_PI 6.283185307179586

static const float TONE_HZ[R1_NTONES] = DSP_TONE_HZ_INIT;
static double g_coef[R1_NTONES];     /* 2 cos(2 pi k / N) */
static float  g_hann[R1_N];
static double g_wsum = 0.0;          /* suma de la ventana, para la escala de amplitud */
static bool   g_init = false;

float r1_tone_hz(int t)  { return TONE_HZ[t]; }
float r1_tone_bin(int t) { return TONE_HZ[t] * (float)R1_N / (float)DSP_FS_HZ; }

bool r1_tones_init(void (*report)(const char *fmt, ...)) {
    bool ok = true;
    for (int t = 0; t < R1_NTONES; t++) {
        double k = (double)TONE_HZ[t] * R1_N / DSP_FS_HZ;
        g_coef[t] = 2.0 * cos(TWO_PI * k / (double)R1_N);
        if (report) report("  campo %d: %.0f Hz  k=%.3f  coef=2cos(w0)=%.6f  w0=%.5f rad\n", t + 1, (double)TONE_HZ[t], k, g_coef[t], TWO_PI * k / R1_N);
        if (fabs(k - round(k)) > 1e-6) { ok = false; if (report) report("  !! k no entero: habra fuga espectral\n"); }
        if (TONE_HZ[t] <= 100.0f)       { ok = false; if (report) report("  !! tono <= 100 Hz\n"); }
    }
    for (int a = 0; a < R1_NTONES; a++)
        for (int b = a + 1; b < R1_NTONES; b++) {
            double sep = fabs((double)TONE_HZ[a] - TONE_HZ[b]);
            if (report) report("  separacion campo %d - campo %d = %.0f Hz (minimo 150)\n", a + 1, b + 1, sep);
            if (sep < 150.0) ok = false;
        }
    g_wsum = 0.0;                            /* ventana Hanning, [TJ13] Ec. (4.32): denominador N-1 */
    for (int n = 0; n < R1_N; n++) { g_hann[n] = (float)(0.5 - 0.5 * cos(TWO_PI * n / (R1_N - 1))); g_wsum += g_hann[n]; }
    g_init = true;
    return ok;
}

float r1_window(int n)      { return g_hann[n]; }
float r1_window_sum(void)   { return (float)g_wsum; }

/* Nucleo del Programa 8.20 de [TJ13]: v(n) = c v(n-1) - v(n-2) + x(n), n = 0..N, con x(N) = 0 (Ec. 8.70-8.71),
 * v(-1) = v(-2) = 0. Despues, X(k) = v(N) - W_N^k v(N-1) (Ecs. 8.72-8.73) y
 * |X(k)|^2 = v(N)^2 + v(N-1)^2 - c v(N) v(N-1) (Ec. 8.74). Doble precision para evitar deriva numerica. */
static double goertzel_core(const float *x, int N, double c, double w0, double *re, double *im) {
    double v1 = 0.0, v2 = 0.0;                      /* v(n-1), v(n-2) */
    for (int n = 0; n <= N; n++) {
        double xn = (n < N) ? (double)x[n] : 0.0;   /* x(N) = 0 */
        double v0 = c * v1 - v2 + xn;
        v2 = v1; v1 = v0;                           /* al salir: v1 = v(N), v2 = v(N-1) */
    }
    if (re) *re = v1 - cos(w0) * v2;                /* Re{v(N) - e^{-j w0} v(N-1)} */
    if (im) *im = sin(w0) * v2;                     /* Im{...} = +sin(w0) v(N-1) */
    double p = v1 * v1 + v2 * v2 - c * v1 * v2;     /* Ec. (8.74) */
    return p > 0.0 ? p : 0.0;
}

double r1_goertzel_dft(const float *x, int N, int k, double *re, double *im) {
    double w0 = TWO_PI * k / N;
    return goertzel_core(x, N, 2.0 * cos(w0), w0, re, im);
}

void r1_goertzel_reset(r1_goertzel_t *g) { memset(g, 0, sizeof *g); }

bool r1_goertzel_push(r1_goertzel_t *g, float x) {
    g->buf[g->n++] = x;
    if (g->n < R1_N) return false;
    g->n = 0;

    /* 1) quitar el nivel medio del bloque (offset del ADC / polarizacion del MAX4466) */
    double sum = 0.0;
    for (int i = 0; i < R1_N; i++) sum += g->buf[i];
    float mean = (float)(sum / R1_N);
    g->out.mean = mean;

    /* 2) ventana Hanning ([TJ13] Ec. 4.32) sobre el bloque sin media; se guarda in situ */
    double e = 0.0;
    for (int i = 0; i < R1_N; i++) {
        float d = g->buf[i] - mean;
        e += (double)d * d;
        g->buf[i] = d * g_hann[i];
    }
    g->out.rms = (float)sqrt(e / R1_N);

    /* 3) Goertzel por tono (Programa 8.20 / Ec. 8.74) y amplitud pico de un solo lado: A = 2 |X| / sum(w)
     *    (Ec. 8.78 de [TJ13], con 2/N sustituido por 2/sum(w) para compensar la ventana). */
    for (int t = 0; t < R1_NTONES; t++) {
        double w0 = TWO_PI * (double)TONE_HZ[t] / DSP_FS_HZ;           /* = 2 pi k / N con k entero */
        double p = goertzel_core(g->buf, R1_N, g_coef[t], w0, NULL, NULL);
        g->out.mag[t] = (float)(2.0 * sqrt(p) / g_wsum);
    }
    return true;
}

int r1_pick_field(const r1_block_t *b, const float *thr) {
    int best = 0;
    for (int t = 1; t < R1_NTONES; t++) if (b->mag[t] > b->mag[best]) best = t;
    return (b->mag[best] >= thr[best]) ? best + 1 : 0;
}

void r1_det_init(r1_detector_t *d) {
    memset(d, 0, sizeof *d);
    d->cal_left = R1_CAL_BLOCKS;
    for (int t = 0; t < R1_NTONES; t++) d->thr[t] = R1_THR_INIT;
}

r1_det_event_t r1_det_update(r1_detector_t *d, const r1_block_t *b) {
    if (d->cal_left > 0) {                       /* umbral = media + K*sigma de la amplitud de ruido (Welford) */
        d->cal_n++;
        for (int t = 0; t < R1_NTONES; t++) {
            float dl = b->mag[t] - d->mean[t];
            d->mean[t] += dl / (float)d->cal_n;
            d->m2[t] += dl * (b->mag[t] - d->mean[t]);
        }
        if (--d->cal_left == 0) {
            for (int t = 0; t < R1_NTONES; t++) {
                float sd = sqrtf(d->m2[t] / (float)(d->cal_n > 1 ? d->cal_n - 1 : 1));
                float thr = d->mean[t] + R1_THR_K * sd;
                d->thr[t] = thr > R1_THR_FLOOR ? thr : R1_THR_FLOOR;
            }
            return R1_DET_CAL_DONE;
        }
        return R1_DET_CALIBRATING;
    }
    int f = r1_pick_field(b, d->thr);
    if (f == d->cand) d->cand_n++; else { d->cand = f; d->cand_n = 1; }
    if (d->cand_n >= 2 && d->cand != d->shown) { d->shown = d->cand; return R1_DET_CHANGED; }
    return R1_DET_STEADY;
}
