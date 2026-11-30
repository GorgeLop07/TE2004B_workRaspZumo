/* Tone-command detector running inside the positioning firmware: the MAX4466 on GP26
 * is sampled at 8 kHz by DMA, conditioned by the FIR/IIR bank and validated with
 * Goertzel (code shared with Pico2wAudioDSP/dsp). Each accepted tone is sent to the
 * Zumo on CAN 0x102 (audio_can.h) through the same MCP2515 as the pose frames. */
#ifndef AUDIO_CMD_H
#define AUDIO_CMD_H
#include <stdbool.h>

void audio_cmd_init(void);          /* after Wi-Fi is up: starts ADC+DMA and the calibration */
void audio_cmd_recalibrate(void);   /* 2.4 s of ambient noise with no tones */
void audio_cmd_poll(void);          /* call every main-loop pass */
void audio_cmd_toggle_verbose(void);
#endif
