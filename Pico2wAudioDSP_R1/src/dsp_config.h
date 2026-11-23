/* Parametros de la Revision 1 (adquisicion + Goertzel + FFT). Un solo lugar
 * para cambiar Fs, tonos o el tamano del bloque. */
#ifndef DSP_CONFIG_H
#define DSP_CONFIG_H

/* REQ-AUD-02: muestreo determinista. Fs = 8 kHz -> Nyquist 4 kHz, mayor que el
 * tono mas alto (1300 Hz) y que su 2do (2600 Hz) y 3er (3900 Hz) armonico. */
#define DSP_FS_HZ            8000

/* REQ-AUD-01: un tono por campo. Separacion 300 Hz (>= 150 Hz), ambos > 100 Hz.
 * Campo 1 (A) = 1000 Hz, campo 2 (B) = 1300 Hz. Con N = 320 caen en los bins
 * 40 y 52 de Goertzel (resolucion Fs/N = 25 Hz): k = F*N/Fs entero, sin fuga. */
#define DSP_NTONES           2
#define DSP_TONE_HZ_INIT     { 1000.0, 1300.0 }

/* REQ-AUD-07: bloque de Goertzel (40 ms) con ventana Hann. */
#define DSP_GOERTZEL_N       320

#endif /* DSP_CONFIG_H */
