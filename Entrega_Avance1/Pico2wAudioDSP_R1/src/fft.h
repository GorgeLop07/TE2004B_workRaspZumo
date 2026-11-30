/* Avance 1 - REQ-AUD-09: FFT de diagnostico en la propia Pico (radix-2, desde cero).
 *
 * Referencia: Tan, L. y Jiang, J. (2013). Digital Signal Processing: Fundamentals and Applications
 * (2.a ed.). Academic Press.  [TJ13]
 *   - FFT por decimacion en el tiempo: Sec. 4.5.2, pp. 128-130, Ecs. (4.46)-(4.54)
 *   - Reordenamiento bit-reverso: Tabla 4.2 y Fig. 4.36 (p. 126)
 *   - Costo (N/2) log2(N) multiplicaciones complejas: p. 126 (5120 para N = 1024)
 *   - Espectro de amplitud A_k = |X(k)|/N, f = k fs/N y resolucion fs/N: Ecs. (4.19)-(4.21), (4.26) (pp. 97-98)
 *   - Ventana Hanning: Ec. (4.32) (p. 110) */
#ifndef R1_FFT_H
#define R1_FFT_H
#include <stdint.h>

#define R1_FFT_N      1024                /* 2^10 */
#define R1_FFT_LOG2N  10
#define R1_FFT_BINS   (R1_FFT_N / 2 + 1)

/* Bit-reverso de `v` con `bits` bits ([TJ13] Tabla 4.2: para 8 puntos 0,1,2,..,7 -> 0,4,2,6,1,5,3,7). */
unsigned r1_bitrev(unsigned v, int bits);
void r1_fft_init(void);                   /* tabla de twiddles y ventana Hann */
/* x: R1_FFT_N muestras en [-1,1] (se quita su media). Salida: amplitud pico de un solo lado
 * A_k = 2|X(k)|/sum(w) de cada bin en dBFS (senoidal de amplitud 1.0 en un bin exacto = 0 dBFS). */
void r1_fft_dbfs(const float *x, float *dbfs /* R1_FFT_BINS */);
#endif
