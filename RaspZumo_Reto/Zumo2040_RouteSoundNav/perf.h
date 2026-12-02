#ifndef PERF_H
#define PERF_H
/* Timing of the control task (evidence for the multicore/RTOS test): longest pass (execution time)
 * and longest period between two pass starts (should stay near 10 ms) since the last read. Written
 * on core 0 by the control task, read and cleared on core 1 by the monitor. */
#include <stdint.h>
void perf_loop_sample(uint32_t us);       /* execution time of one control pass */
void perf_period_sample(uint32_t us);     /* time since the previous pass started */
uint32_t perf_loop_max_us(void);          /* returns the maximum and clears it */
uint32_t perf_period_max_us(void);
#endif
