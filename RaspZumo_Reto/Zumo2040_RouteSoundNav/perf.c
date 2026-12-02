#include "perf.h"
#include "FreeRTOS.h"
#include "task.h"

/* Two words read-and-cleared from the other core: a kernel critical section (interrupts off + the
 * hardware spinlock) is cheaper than a mutex for a few instructions. */
static uint32_t loop_max_us, period_max_us;

static void keep_max(uint32_t *m, uint32_t v)
{
    taskENTER_CRITICAL();
    if (v > *m) *m = v;
    taskEXIT_CRITICAL();
}

static uint32_t take(uint32_t *m)
{
    taskENTER_CRITICAL();
    uint32_t v = *m;
    *m = 0;
    taskEXIT_CRITICAL();
    return v;
}

void perf_loop_sample(uint32_t us) { keep_max(&loop_max_us, us); }
void perf_period_sample(uint32_t us) { keep_max(&period_max_us, us); }
uint32_t perf_loop_max_us(void) { return take(&loop_max_us); }
uint32_t perf_period_max_us(void) { return take(&period_max_us); }
