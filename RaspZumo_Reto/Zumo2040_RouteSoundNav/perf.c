#include "perf.h"
static volatile uint32_t max_us;
void perf_loop_sample(uint32_t us) { if (us > max_us) max_us = us; }
uint32_t perf_loop_max_us(void) { uint32_t v = max_us; max_us = 0; return v; }
