#ifndef SAMPLER_H
#define SAMPLER_H
/*
 * GrayTask (FreeRTOS, pinned to core 1): reads the five reflectance sensors (RC discharge time, a
 * busy-wait of up to 5 ms with interrupts off) every 20 ms and publishes the latest reading. The
 * control task on core 0 never waits for a sensor: it copies the newest sample under a mutex that
 * only covers the copy (the slow read happens outside it).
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

void sampler_init(void);                      /* creates the mutex (before the scheduler starts) */
void gray_task(void *params);                 /* the FreeRTOS task */
bool sampler_latest(gray_sample_t *out);      /* false until the first reading */
void sampler_stats(sampler_stats_t *out);
#endif
