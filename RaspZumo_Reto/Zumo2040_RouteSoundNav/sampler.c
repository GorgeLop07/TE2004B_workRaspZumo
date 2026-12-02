#include "sampler.h"
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include "pico/stdlib.h"

#define SAMPLER_PERIOD_MS 20

static SemaphoreHandle_t lock;      /* protects latest + stats: written on core 1, read on core 0 */
static gray_sample_t latest;
static sampler_stats_t stats;

void sampler_init(void)
{
    lock = xSemaphoreCreateMutex();
    configASSERT(lock != NULL);
}

void gray_task(void *params)
{
    (void)params;
    graylevel_init();
    TickType_t last_wake = xTaskGetTickCount();
    while (true) {
        gray_sample_t s;                                  /* private: on this task's stack */
        uint32_t t0 = time_us_32();
        s.timeout_mask = graylevel_read_us(s.us);         /* slow part, OUTSIDE the mutex */
        uint32_t dt = time_us_32() - t0;
        s.t_ms = to_ms_since_boot(get_absolute_time());

        xSemaphoreTake(lock, portMAX_DELAY);              /* critical section: copy only */
        s.seq = latest.seq + 1;
        latest = s;
        ++stats.samples;
        stats.last_read_us = dt;
        if (dt > stats.max_read_us) stats.max_read_us = dt;
        xSemaphoreGive(lock);

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(SAMPLER_PERIOD_MS));   /* blocks: frees core 1 */
    }
}

bool sampler_latest(gray_sample_t *out)
{
    xSemaphoreTake(lock, portMAX_DELAY);
    *out = latest;
    xSemaphoreGive(lock);
    return out->seq != 0;
}

void sampler_stats(sampler_stats_t *out)
{
    xSemaphoreTake(lock, portMAX_DELAY);
    *out = stats;
    xSemaphoreGive(lock);
}
