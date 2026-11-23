/* Revision 1 - REQ-AUD-09: FFT de diagnostico en la propia Pico (radix-2, desde cero). */
#ifndef R1_FFT_H
#define R1_FFT_H
#include <stdint.h>

#define R1_FFT_N      1024                /* 2^10 */
#define R1_FFT_LOG2N  10
#define R1_FFT_BINS   (R1_FFT_N / 2 + 1)

void r1_fft_init(void);                   /* tabla de twiddles y ventana Hann */
/* x: R1_FFT_N muestras en [-1,1] (se quita su media). Salida: amplitud pico
 * de cada bin en dBFS (senoidal de amplitud 1.0 en un bin exacto = 0 dBFS). */
void r1_fft_dbfs(const float *x, float *dbfs /* R1_FFT_BINS */);
#endif
