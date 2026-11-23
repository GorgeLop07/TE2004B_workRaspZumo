/* SIMULACION del canal del microfono (NO es una medicion fisica).
 * Modelo supuesto del MAX4466 + ADC: polarizacion VCC/2 con un pequeno error, ruido de banda ancha,
 * zumbido de 60 Hz y cuantizacion de 12 bits. La senal pasa por el MISMO codigo de src/ que corre en la Pico
 * (r1_goertzel_push y r1_det_update). Parametros editables abajo. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "tone_goertzel.h"

#define FS DSP_FS_HZ
/* ---- supuestos del modelo (escala completa = 1.0 = 1.65 V) ---- */
static const double BIAS_ERR  = 0.03;    /* error de polarizacion: +0.03 FS = +50 mV */
static const double NOISE_RMS = 0.010;   /* ruido de banda ancha: 0.010 FS = 16.5 mV rms */
static const double HUM_AMP   = 0.003;   /* zumbido de 60 Hz: 0.003 FS */

static double gauss(void) {
    double u1 = (rand() + 1.0) / (RAND_MAX + 2.0), u2 = (rand() + 1.0) / (RAND_MAX + 2.0);
    return sqrt(-2.0 * log(u1)) * cos(6.283185307179586 * u2);
}
static long n_glob = 0;
static float sample(double A, double f, double ph, int *counts) {
    double x = BIAS_ERR + HUM_AMP * sin(6.283185307179586 * 60.0 * n_glob / FS) + NOISE_RMS * gauss();
    if (A > 0) x += A * sin(6.283185307179586 * f * n_glob / FS + ph);
    long c = lround(x * 2048.0) + 2048; if (c < 0) c = 0; if (c > 4095) c = 4095;
    n_glob++; if (counts) *counts = (int)c;
    return ((float)c - 2048.0f) / 2048.0f;
}

int main(void) {
    srand(12345);
    r1_tones_init(NULL);
    printf("SIMULACION del canal MAX4466 + ADC (no es medicion fisica). Modelo: sesgo +%.3f FS, ruido %.4f FS rms, zumbido 60 Hz %.4f FS, 12 bits.\n\n", BIAS_ERR, NOISE_RMS, HUM_AMP);

    /* 1) calibracion en silencio */
    r1_goertzel_t g; r1_goertzel_reset(&g); r1_detector_t cal; r1_det_init(&cal);
    double sum = 0, mn = 4095, mx = 0; long ns = 0; int cnt, clip = 0;
    int ev = 0;
    for (int i = 0; ev != R1_DET_CAL_DONE; i++) {
        float x = sample(0, 0, 0, &cnt); sum += cnt; ns++; if (cnt < mn) mn = cnt; if (cnt > mx) mx = cnt; if (cnt <= 4 || cnt >= 4091) clip++;
        if (r1_goertzel_push(&g, x)) ev = r1_det_update(&cal, &g.out);
    }
    printf("1) Calibracion (%d bloques = %.1f s en silencio): nivel medio %.1f cuentas, pico a pico %.0f cuentas, recorte %d\n", R1_CAL_BLOCKS, R1_CAL_BLOCKS * 1000.0 * R1_N / FS / 1000.0, sum / ns, mx - mn, clip);
    printf("   amplitud de ruido en los bins: media %.5f / %.5f, umbrales calibrados: %.4f (%.0f Hz) y %.4f (%.0f Hz) [piso %.2f]\n\n",
           cal.mean[0], cal.mean[1], cal.thr[0], r1_tone_hz(0), cal.thr[1], r1_tone_hz(1), R1_THR_FLOOR);

    /* 2) falsas alarmas en silencio */
    int fa = 0; const int mins = 10; r1_detector_t d = cal; r1_goertzel_reset(&g);
    for (long i = 0; i < (long)mins * 60 * FS; i++) if (r1_goertzel_push(&g, sample(0, 0, 0, NULL))) if (r1_det_update(&d, &g.out) == R1_DET_CHANGED && d.shown) fa++;
    printf("2) Falsas alarmas en %d min de silencio: %d\n\n", mins, fa);

    /* 3) deteccion contra amplitud del tono */
    printf("3) Deteccion contra amplitud (200 pruebas por punto y por tono, fase aleatoria, tono de 1 s)\n");
    printf("   %-9s %-9s | %-26s | %-26s\n", "A [FS]", "A [mV]", "campo 1 (1000 Hz): ok% lat[ms]", "campo 2 (1300 Hz): ok% lat[ms]");
    const double amps[] = {0.005, 0.008, 0.010, 0.012, 0.015, 0.020, 0.050, 0.100, 0.300, 0.900};
    for (unsigned a = 0; a < sizeof amps / sizeof *amps; a++) {
        printf("   %-9.3f %-9.1f |", amps[a], amps[a] * 1650.0);
        for (int t = 0; t < R1_NTONES; t++) {
            int ok = 0, wrong = 0; double lat = 0;
            for (int trial = 0; trial < 200; trial++) {
                r1_detector_t dd = cal; r1_goertzel_reset(&g);
                int pre = (int)(0.4 * FS) + rand() % (R1_N), total = pre + FS;   /* onset aleatorio dentro del bloque */
                double ph = 6.283185307179586 * rand() / RAND_MAX; int got = 0;
                for (int i = 0; i < total; i++) {
                    float x = sample(i >= pre ? amps[a] : 0.0, r1_tone_hz(t), ph, NULL);
                    if (r1_goertzel_push(&g, x) && r1_det_update(&dd, &g.out) == R1_DET_CHANGED && dd.shown && !got) {
                        got = 1; if (dd.shown == t + 1 && i >= pre) { ok++; lat += (i - pre) * 1000.0 / FS; } else wrong++;
                    }
                }
            }
            printf(" %5.1f%% (mal %d) %6.0f   |", 100.0 * ok / 200, wrong, ok ? lat / ok : 0.0);
        }
        printf("\n");
    }
    printf("\nNota: latencia = desde que empieza el tono hasta que el detector lo reporta (2 bloques de 40 ms consecutivos).\n");
    return 0;
}
