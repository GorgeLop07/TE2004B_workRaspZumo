/* Revision 1 - REQ-AUD-01 (mapeo de tonos) y REQ-AUD-07 (Goertzel).
 * Sin filtros ni ruido: la senal del microfono entra directa al Goertzel.
 * Fuente unica para la Pico y para la prueba en PC (host/r1_test.c). */
#ifndef R1_TONE_GOERTZEL_H
#define R1_TONE_GOERTZEL_H
#include <stdbool.h>
#include "dsp_config.h"

#define R1_NTONES DSP_NTONES
#define R1_N      DSP_GOERTZEL_N      /* muestras por bloque */

typedef struct {
    float mag[R1_NTONES];   /* amplitud pico estimada de cada tono (escala completa = 1.0) */
    float mean;             /* nivel medio (DC) del bloque, ya restado */
    float rms;              /* RMS de la senal sin DC */
} r1_block_t;

typedef struct { float buf[R1_N]; int n; r1_block_t out; } r1_goertzel_t;

/* Tabla de tonos y comprobaciones REQ-AUD-01. Devuelve false si algun tono no
 * cumple (separacion >= 150 Hz, > 100 Hz, k entero). Imprime con `report` si no es NULL. */
bool  r1_tones_init(void (*report)(const char *fmt, ...));
float r1_tone_hz(int t);
float r1_tone_bin(int t);               /* k = F*N/Fs */

void  r1_goertzel_reset(r1_goertzel_t *g);
/* x en [-1,1] (puede traer DC). true cuando se completo un bloque (g->out valido). */
bool  r1_goertzel_push(r1_goertzel_t *g, float x);

/* Decision simple por umbral: campo 1..R1_NTONES, 0 = ninguno. Sin validacion
 * (la validacion robusta es REQ-AUD-08, fase posterior). */
int   r1_pick_field(const r1_block_t *b, const float *thr);

/* ---- Detector por umbral (calibracion con ruido ambiente + decision de campo) ---- */
#define R1_CAL_BLOCKS   40      /* 1.6 s de ambiente */
#define R1_THR_K        6.0f    /* umbral = media + K sigma */
#define R1_THR_FLOOR    0.01f   /* piso absoluto (-40 dBFS) */
#define R1_THR_INIT     0.05f   /* umbral antes de calibrar */
typedef enum { R1_DET_CALIBRATING = 0, R1_DET_CAL_DONE, R1_DET_STEADY, R1_DET_CHANGED } r1_det_event_t;
typedef struct {
    int   cal_left, cal_n;
    float mean[R1_NTONES], m2[R1_NTONES], thr[R1_NTONES];
    int   shown, cand, cand_n;      /* campo mostrado y candidato (2 bloques seguidos) */
} r1_detector_t;
void           r1_det_init(r1_detector_t *d);          /* reinicia y arranca la calibracion */
r1_det_event_t r1_det_update(r1_detector_t *d, const r1_block_t *b);   /* un bloque; d->shown = campo vigente */
#endif
