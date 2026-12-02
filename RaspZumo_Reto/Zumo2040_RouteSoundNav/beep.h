#ifndef BEEP_H
#define BEEP_H
/* Zumo buzzer on GP7, driven by PWM. Non-blocking: beep() starts a pattern and beep_update(),
 * called every control pass, plays it out. Feedback when no USB cable is connected (REQ-ZUM-10). */
#include <stdint.h>
typedef enum { BEEP_OK, BEEP_FAIL, BEEP_REFUSED, BEEP_START } beep_pattern_t;
void beep_init(void);
void beep(beep_pattern_t p);
void beep_update(uint32_t now_ms);
#endif
