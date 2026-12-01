#ifndef AUDIO_CORE_H
#define AUDIO_CORE_H
/*
 * Core 1 of the Pico 2 W: tone detector. The MAX4466 on GP26 is sampled at 8 kHz by ADC+DMA (no CPU
 * involved); core 1 pulls the samples, runs the FIR/IIR bank + Goertzel (dsp/) and pushes each accepted
 * tone into a queue. Core 0 owns Wi-Fi and the MCP2515, so it pops the queue and sends CAN 0x102:
 * the SPI bus never has two users.
 */
#include <stdbool.h>
#include <stdint.h>

typedef struct { uint8_t field; float snr_db; float mag; } audio_event_t;

typedef struct {
    uint32_t blocks;          /* 40 ms Goertzel blocks processed          */
    uint32_t chunk_max_us;    /* longest DSP pass over one chunk of samples */
    uint32_t overruns;        /* ADC ring overruns (core 1 too slow)      */
    uint32_t dropped;         /* events lost because the queue was full   */
} audio_stats_t;

void audio_core_start(void);                    /* launches core 1 */
bool audio_core_pop_event(audio_event_t *ev);   /* core 0: false when empty */
void audio_core_recalibrate(void);              /* core 0 -> core 1 request (2.4 s of quiet) */
void audio_core_stats(audio_stats_t *out);
#endif
