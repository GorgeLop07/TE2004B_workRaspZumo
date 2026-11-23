/* Prueba en PC de la Avance 1: mismo codigo de src/ que corre en la Pico. Incluye la verificacion con los ejemplos
 * numericos de Tan y Jiang (2013): Ejemplos 8.26, 8.27 y 8.29 (Goertzel) y Tabla 4.2 (bit-reverso).
 * Senal sintetica -> cuantizada a 12 bits como el ADC -> Goertzel y FFT. */
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include "tone_goertzel.h"
#include "fft.h"

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("  FALLA: "); printf(__VA_ARGS__); printf("\n"); } } while (0)
static void rep(const char *f, ...) { va_list a; va_start(a, f); vprintf(f, a); va_end(a); }

static float adc12(float v) { /* 12 bits, 2048 = 0 V, recorta */
    int c = (int)lroundf(v * 2048.0f) + 2048; if (c < 0) c = 0; if (c > 4095) c = 4095;
    return ((float)c - 2048.0f) / 2048.0f;
}

/* Alimenta 1 s de senal (A1 a f1, A2 a f2) y devuelve la mediana de las amplitudes de bloque */
static void run(float f1, float a1, float f2, float a2, float dc, float out[R1_NTONES], float *rms) {
    r1_goertzel_t g; r1_goertzel_reset(&g);
    float m[R1_NTONES][64]; int nb = 0;
    for (int i = 0; i < DSP_FS_HZ && nb < 64; i++) {
        float x = dc + a1 * sinf(6.2831853f * f1 * i / DSP_FS_HZ) + a2 * sinf(6.2831853f * f2 * i / DSP_FS_HZ + 0.7f);
        if (r1_goertzel_push(&g, adc12(x))) { for (int t = 0; t < R1_NTONES; t++) m[t][nb] = g.out.mag[t]; *rms = g.out.rms; nb++; }
    }
    for (int t = 0; t < R1_NTONES; t++) out[t] = m[t][nb / 2];
}

int main(void) {
    printf("== REQ-AUD-01: tabla de tonos ==\n");
    CHECK(r1_tones_init(rep), "tonos no cumplen separacion/k entero");


    printf("== Verificacion con el libro [TJ13] Tan y Jiang (2013) ==\n");
    {   /* Ejemplo 8.26 (pp. 379-380) y 8.28 (p. 382): x = [1 2 3 4], k = 1 -> X(1) = -2 + j2, A = 0.7071 */
        const float x[4] = {1, 2, 3, 4}; double re, im;
        double p = r1_goertzel_dft(x, 4, 1, &re, &im);
        printf("  Ej. 8.26: X(1) = %.4f %+.4fj, |X|^2 = %.4f, A = sqrt(|X|^2)/N = %.4f (libro: -2+2j, 8, 0.7071)\n", re, im, p, sqrt(p) / 4);
        CHECK(fabs(re + 2.0) < 1e-9 && fabs(im - 2.0) < 1e-9 && fabs(p - 8.0) < 1e-9, "Ejemplo 8.26 de [TJ13]");
        /* Ejemplo 8.27 (pp. 381-382): k = 0 -> X(0) = 10, |X|^2 = 100, A0 = 2.5 */
        p = r1_goertzel_dft(x, 4, 0, &re, &im);
        printf("  Ej. 8.27: X(0) = %.4f %+.4fj, |X|^2 = %.4f, A0 = %.4f (libro: 10, 100, 2.5)\n", re, im, p, sqrt(p) / 4);
        CHECK(fabs(re - 10.0) < 1e-9 && fabs(im) < 1e-9 && fabs(p - 100.0) < 1e-9, "Ejemplo 8.27 de [TJ13]");
        /* Ejemplo 8.29 (p. 385): fs = 8000, N = 205 -> coeficientes 2cos(2 pi 22/205) = 1.5623 y 2cos(2 pi 31/205) = 1.1631 */
        double c22 = 2 * cos(2 * 3.14159265358979 * 22 / 205), c31 = 2 * cos(2 * 3.14159265358979 * 31 / 205);
        printf("  Ej. 8.29: 2cos(2pi*22/205) = %.4f, 2cos(2pi*31/205) = %.4f (libro: 1.5623, 1.1631)\n", c22, c31);
        CHECK(fabs(c22 - 1.5623) < 5e-5 && fabs(c31 - 1.1631) < 5e-5, "coeficientes del Ejemplo 8.29");
        /* Tabla 4.2 (p. 126): bit-reverso de 8 puntos */
        const unsigned tab[8] = {0, 4, 2, 6, 1, 5, 3, 7}; int okb = 1;
        for (unsigned i = 0; i < 8; i++) if (r1_bitrev(i, 3) != tab[i]) okb = 0;
        printf("  Tabla 4.2: bit-reverso (3 bits) = %u %u %u %u %u %u %u %u (libro: 0 4 2 6 1 5 3 7)\n", r1_bitrev(0,3), r1_bitrev(1,3), r1_bitrev(2,3), r1_bitrev(3,3), r1_bitrev(4,3), r1_bitrev(5,3), r1_bitrev(6,3), r1_bitrev(7,3));
        CHECK(okb, "Tabla 4.2 de [TJ13]");
        /* Ventana Hanning Ec. (4.32): sum w = (N-1)/2 */
        printf("  Ec. 4.32: sum w[n] = %.4f (esperado (N-1)/2 = %.1f)\n", r1_window_sum(), (R1_N - 1) / 2.0);
        CHECK(fabs(r1_window_sum() - (R1_N - 1) / 2.0) < 1e-2, "suma de la ventana");
    }
    {   /* Goertzel de un bin = DFT directa (N = 320, k = 40) y bloque completo = DFT directa de los datos con ventana */
        static float xr[R1_N]; srand(7);
        for (int i = 0; i < R1_N; i++) xr[i] = (float)rand() / RAND_MAX - 0.5f;
        double re, im, p = r1_goertzel_dft(xr, R1_N, 40, &re, &im), dr = 0, di = 0;
        for (int i = 0; i < R1_N; i++) { dr += xr[i] * cos(6.283185307179586 * 40 * i / R1_N); di -= xr[i] * sin(6.283185307179586 * 40 * i / R1_N); }
        printf("  Goertzel vs DFT directa (N=320, k=40): dif Re %.2e, dif Im %.2e\n", fabs(re - dr), fabs(im - di));
        CHECK(fabs(re - dr) < 1e-9 && fabs(im - di) < 1e-9 && fabs(p - (dr * dr + di * di)) < 1e-6, "Goertzel contra DFT directa");
        r1_goertzel_t g; r1_goertzel_reset(&g);
        for (int i = 0; i < R1_N; i++) r1_goertzel_push(&g, xr[i]);
        double mean = 0; for (int i = 0; i < R1_N; i++) mean += xr[i]; mean /= R1_N;
        double maxrel = 0;
        for (int t = 0; t < R1_NTONES; t++) {
            double kk = r1_tone_bin(t), a = 0, b = 0;
            for (int i = 0; i < R1_N; i++) { double v = (xr[i] - mean) * r1_window(i); a += v * cos(6.283185307179586 * kk * i / R1_N); b -= v * sin(6.283185307179586 * kk * i / R1_N); }
            double ref = 2.0 * sqrt(a * a + b * b) / r1_window_sum(), rel = fabs(g.out.mag[t] - ref) / ref; if (rel > maxrel) maxrel = rel;
        }
        printf("  bloque (media + Hanning + Goertzel) vs DFT directa de los mismos datos: error relativo max %.2e\n", maxrel);
        CHECK(maxrel < 1e-5, "bloque de Goertzel contra DFT directa con ventana");
    }
    printf("== REQ-AUD-07: Goertzel (Fs=%d, N=%d, bloque %d ms) ==\n", DSP_FS_HZ, R1_N, 1000 * R1_N / DSP_FS_HZ);
    float thr[R1_NTONES] = { 0.02f, 0.02f }, mag[R1_NTONES], rms;
    const float amps[] = { 0.5f, 0.1f, 0.03f };
    for (int ai = 0; ai < 3; ai++)
        for (int t = 0; t < R1_NTONES; t++) {
            run(r1_tone_hz(t), amps[ai], 1234.5f, 0.0f, 0.02f, mag, &rms);   /* 0.02 = offset de ADC */
            float err = fabsf(mag[t] - amps[ai]) / amps[ai] * 100.0f;
            printf("  tono %d (%.0f Hz) A=%.2f -> Goertzel A_est=%.4f (err %.2f %%), otro=%.5f\n", t + 1, r1_tone_hz(t), amps[ai], mag[t], err, mag[1 - t]);
            CHECK(err < 2.0f, "amplitud estimada fuera de 2 %%");
            CHECK(mag[1 - t] < 0.01f * amps[ai] + 0.002f, "fuga hacia el otro tono");
        }
    /* mapeo: campo 1 y 2 y 'ninguno' */
    r1_goertzel_t g; r1_goertzel_reset(&g);
    for (int t = 0; t <= 2; t++) {
        int got = -1;
        for (int i = 0; i < 2 * R1_N; i++) {
            float x = (t == 0) ? 0.0f : 0.2f * sinf(6.2831853f * r1_tone_hz(t - 1) * i / DSP_FS_HZ);
            if (r1_goertzel_push(&g, adc12(x))) got = r1_pick_field(&g.out, thr);
        }
        printf("  senal = %s -> campo %d\n", t == 0 ? "silencio" : (t == 1 ? "A" : "B"), got);
        CHECK(got == t, "mapeo incorrecto (esperado %d)", t);
    }
    /* un tono a mitad de camino entre A y B no debe pasar el umbral: cae fuera del lobulo principal de ambos bins */
    float fmid = 0.5f * (r1_tone_hz(0) + r1_tone_hz(1));
    run(fmid, 0.2f, 1234.5f, 0.0f, 0.0f, mag, &rms);
    printf("  tono de %.0f Hz (entre A y B, A=0.2): lectura campo1=%.5f campo2=%.5f\n", fmid, mag[0], mag[1]);
    CHECK(mag[0] < 0.02f && mag[1] < 0.02f, "un tono intermedio se cuela en un campo");
    /* dos tonos a la vez: cada Goertzel mide el suyo */
    run(r1_tone_hz(0), 0.2f, r1_tone_hz(1), 0.1f, 0.0f, mag, &rms);
    printf("  A=0.2 y B=0.1 a la vez -> %.4f y %.4f\n", mag[0], mag[1]);
    CHECK(fabsf(mag[0] - 0.2f) < 0.004f && fabsf(mag[1] - 0.1f) < 0.002f, "mezcla A+B");

    printf("== REQ-AUD-09: FFT %d puntos (dF = %.3f Hz) ==\n", R1_FFT_N, (float)DSP_FS_HZ / R1_FFT_N);
    r1_fft_init();
    static float x[R1_FFT_N], db[R1_FFT_BINS];
    for (int t = 0; t < R1_NTONES; t++) {
        for (int i = 0; i < R1_FFT_N; i++) x[i] = adc12(0.02f + 0.3f * sinf(6.2831853f * r1_tone_hz(t) * i / DSP_FS_HZ));
        r1_fft_dbfs(x, db);
        int pk = 1; for (int k = 2; k < R1_FFT_BINS; k++) if (db[k] > db[pk]) pk = k;
        float fpk = pk * (float)DSP_FS_HZ / R1_FFT_N;
        printf("  tono %d (%.0f Hz, A=0.3 = %.1f dBFS): pico en bin %d = %.1f Hz, %.2f dBFS\n", t + 1, r1_tone_hz(t), 20 * log10f(0.3f), pk, fpk, db[pk]);
        CHECK(fabsf(fpk - r1_tone_hz(t)) <= 0.5f * DSP_FS_HZ / R1_FFT_N + 1e-3f, "pico en frecuencia equivocada");
        CHECK(fabsf(db[pk] - 20 * log10f(0.3f)) < 1.5f, "amplitud FFT fuera de +-1.5 dB (scalloping max 1.42)");
    }
    /* comparacion con una DFT directa en 3 bins */
    for (int i = 0; i < R1_FFT_N; i++) x[i] = 0.3f * sinf(6.2831853f * 1000.0f * i / DSP_FS_HZ) + 0.1f * sinf(6.2831853f * 2500.3f * i / DSP_FS_HZ);
    r1_fft_dbfs(x, db);
    double maxd = 0;
    for (int k = 1; k < R1_FFT_BINS - 1; k += 17) {
        double xr = 0, xi = 0, s = 0, m = 0;
        for (int i = 0; i < R1_FFT_N; i++) m += x[i];
        m /= R1_FFT_N;
        for (int i = 0; i < R1_FFT_N; i++) { double w = 0.5 - 0.5 * cos(6.283185307179586 * i / (R1_FFT_N - 1)); s += w; xr += (x[i] - m) * w * cos(6.283185307179586 * k * i / R1_FFT_N); xi -= (x[i] - m) * w * sin(6.283185307179586 * k * i / R1_FFT_N); }
        double ref = 20 * log10(2 * sqrt(xr * xr + xi * xi) / s + 1e-9);
        if (ref > -80 && fabs(ref - db[k]) > maxd) maxd = fabs(ref - db[k]);
    }
    printf("  FFT vs DFT directa (bins con > -80 dBFS): error max %.4f dB\n", maxd);
    CHECK(maxd < 0.05, "FFT no coincide con la DFT");

    printf(fails ? "\n%d PRUEBA(S) FALLARON\n" : "\nTODAS LAS PRUEBAS PASAN\n", fails);
    return fails != 0;
}
