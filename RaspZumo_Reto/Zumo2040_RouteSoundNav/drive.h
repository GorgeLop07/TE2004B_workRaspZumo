#ifndef DRIVE_H
#define DRIVE_H
/*
 * Closed-loop wheel speed: a PI "trim" per wheel, computed from the encoder ticks
 * counted since the last feedback step, is added to the commanded PWM so both wheels
 * turn at the speed that was asked for (R-closed-loop motion). One place owns every
 * motor command, so stopping/resetting is a single call.
 */
#include <stdbool.h>
#include <stdint.h>
#include "pico/stdlib.h"

typedef struct {
    int32_t req_l, req_r;      /* commanded PWM before the trim          */
    int32_t cmd_l, cmd_r;      /* PWM actually sent to the motors        */
    int32_t trim_l, trim_r;
    float   integ_l, integ_r;
    int32_t win_l, win_r;      /* encoder ticks since the last feedback  */
    float   req_sum_l, req_sum_r; /* requests since the last feedback (the lap commands every 10 ms) */
    int     req_n;
    bool    active;            /* a previous feedback interval exists    */
    absolute_time_t last_fb;
} drive_t;

void drive_reset(drive_t *d, absolute_time_t now);   /* stop motors, clear trim, window and requests */
void drive_stop(drive_t *d);                         /* motors off, keep the trim state              */
void drive_add_ticks(drive_t *d, int32_t dl, int32_t dr);
/* Closes the feedback interval: updates the trim, clears the window and returns the ticks
 * counted in it (for the log). */
void drive_feedback(drive_t *d, absolute_time_t now, int32_t *win_l, int32_t *win_r);
void drive_command(drive_t *d, int32_t want_l, int32_t want_r);  /* with trim    */
void drive_pivot(drive_t *d, int32_t l, int32_t r);              /* no trim      */
int32_t drive_clamp(int32_t pwm);
#endif
