#include "sampler.h"
#include "pico/multicore.h"
#include "pico/critical_section.h"
#include "pico/stdlib.h"

#define SAMPLER_PERIOD_MS 20

static critical_section_t lock;     /* spin lock shared by both cores */
static gray_sample_t latest;
static sampler_stats_t stats;

static void core1_main(void)
{
    graylevel_init();
    while (true) {
        uint32_t t0 = time_us_32();
        gray_sample_t s;
        s.timeout_mask = graylevel_read_us(s.us);
        uint32_t dt = time_us_32() - t0;
        s.t_ms = to_ms_since_boot(get_absolute_time());
        critical_section_enter_blocking(&lock);
        s.seq = latest.seq + 1;
        latest = s;
        ++stats.samples;
        stats.last_read_us = dt;
        if (dt > stats.max_read_us) stats.max_read_us = dt;
        critical_section_exit(&lock);
        busy_wait_ms(SAMPLER_PERIOD_MS);   /* not sleep_ms: both cores sleeping on the shared timer alarm can lose a wake-up */
    }
}

void sampler_start(void)
{
    critical_section_init(&lock);
    multicore_launch_core1(core1_main);
}

bool sampler_latest(gray_sample_t *out)
{
    critical_section_enter_blocking(&lock);
    *out = latest;
    critical_section_exit(&lock);
    return out->seq != 0;
}

void sampler_stats(sampler_stats_t *out)
{
    critical_section_enter_blocking(&lock);
    *out = stats;
    critical_section_exit(&lock);
}
