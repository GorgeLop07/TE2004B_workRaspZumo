#ifndef GRAYLEVEL_H
#define GRAYLEVEL_H

#include <stdbool.h>
#include <stdint.h>

/*
 * Five reflectance sensors of the Zumo 2040 read as RC discharge time in
 * microseconds (adapted from the team's GrayLevel.c). A LONGER time means a
 * DARKER surface: white ~ small values, black ~ large values (up to the timeout).
 *
 *   S1 GP22 (outer left) .. S5 GP18 (outer right), emitters on GP26.
 *
 * Unlike the stand-alone GrayLevel.c this does NOT touch GP14..GP17: GP14/GP15
 * are the motor PWM outputs used by this firmware.
 */
#define GRAY_SENSOR_COUNT 5
#define GRAY_TIMEOUT_US   5000u

void graylevel_init(void);

/* Fills readings[0..4] (S1..S5, microseconds). Returns a mask of the sensors
 * that timed out (bit 0 = S1). Interrupts are off for the duration of the
 * read: a few hundred microseconds on white, up to GRAY_TIMEOUT_US on black. */
uint32_t graylevel_read_us(uint32_t readings[GRAY_SENSOR_COUNT]);

#endif
