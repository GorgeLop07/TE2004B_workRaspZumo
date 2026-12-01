#ifndef SAMPLER_H
#define SAMPLER_H
/*
 * Core 1 of the Zumo: reads the five reflectance sensors (RC discharge time, a busy-wait
 * of up to 5 ms with interrupts off) in a loop and publishes the latest reading. Core 0 never
 * waits for a sensor: it just copies the newest sample under a short critical section.
 */
#include <stdbool.h>
#include <stdint.h>
#include "graylevel.h"

typedef struct {
    uint32_t seq;                    /* +1 per new reading (0 = none yet)     */
    uint32_t t_ms;                   /* time stamp, ms since boot             */
    uint32_t us[GRAY_SENSOR_COUNT];  /* S1..S5 discharge time                 */
    uint32_t timeout_mask;
} gray_sample_t;

typedef struct {
    uint32_t samples;                /* readings published since boot         */
    uint32_t last_read_us, max_read_us;
} sampler_stats_t;

void sampler_start(void);                     /* launches core 1 */
bool sampler_latest(gray_sample_t *out);      /* false until the first reading */
void sampler_stats(sampler_stats_t *out);
#endif
