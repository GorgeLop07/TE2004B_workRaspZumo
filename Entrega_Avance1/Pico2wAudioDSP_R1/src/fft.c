/* FFT radix-2 por decimacion en el tiempo: [TJ13] Sec. 4.5.2 (pp. 128-130). Ver fft.h. */
#include <math.h>
#include "fft.h"

#define TWO_PI 6.283185307179586f
static float tw_re[R1_FFT_N / 2], tw_im[R1_FFT_N / 2];   /* W_N^k = e^{-j 2 pi k / N} */
static float win[R1_FFT_N];
static uint16_t rev[R1_FFT_N];
static float re[R1_FFT_N], im[R1_FFT_N];
static float win_sum;

unsigned r1_bitrev(unsigned v, int bits) {
    unsigned r = 0;
    for (int b = 0; b < bits; b++) { r = (r << 1) | (v & 1); v >>= 1; }
    return r;
}

void r1_fft_init(void) {
    for (int k = 0; k < R1_FFT_N / 2; k++) { tw_re[k] = cosf(TWO_PI * k / R1_FFT_N); tw_im[k] = -sinf(TWO_PI * k / R1_FFT_N); }
    win_sum = 0.0f;
    for (int n = 0; n < R1_FFT_N; n++) {
        win[n] = 0.5f - 0.5f * cosf(TWO_PI * n / (R1_FFT_N - 1));   /* Hanning, [TJ13] Ec. (4.32) */
        win_sum += win[n];                                          /* = (N-1)/2 */
        rev[n] = (uint16_t)r1_bitrev((unsigned)n, R1_FFT_LOG2N);    /* Tabla 4.2 */
    }
}

void r1_fft_dbfs(const float *x, float *dbfs) {
    float mean = 0.0f;
    for (int n = 0; n < R1_FFT_N; n++) mean += x[n];
    mean /= R1_FFT_N;
    for (int n = 0; n < R1_FFT_N; n++) { re[rev[n]] = (x[n] - mean) * win[n]; im[rev[n]] = 0.0f; }

    /* 10 etapas de mariposas, [TJ13] Ecs. (4.52) y (4.54): X(k) = G(k) + W^k H(k) ; X(k+N/2) = G(k) - W^k H(k) */
    for (int len = 2; len <= R1_FFT_N; len <<= 1) {
        int half = len >> 1, step = R1_FFT_N / len;
        for (int i = 0; i < R1_FFT_N; i += len)
            for (int k = 0; k < half; k++) {
                float wr = tw_re[k * step], wi = tw_im[k * step];
                int a = i + k, b = a + half;
                float vr = re[b] * wr - im[b] * wi, vi = re[b] * wi + im[b] * wr;
                re[b] = re[a] - vr; im[b] = im[a] - vi;
                re[a] += vr;        im[a] += vi;
            }
    }
    for (int k = 0; k < R1_FFT_BINS; k++) {
        float A = 2.0f * sqrtf(re[k] * re[k] + im[k] * im[k]) / win_sum;   /* amplitud pico: 2|X|/sum(w) (cf. Ec. 4.19) */
        dbfs[k] = 20.0f * log10f(A + 1e-9f);
    }
}
