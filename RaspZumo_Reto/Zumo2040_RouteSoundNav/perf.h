#ifndef PERF_H
#define PERF_H
/* Loop-time meter for the multicore evidence: longest control-loop pass on core 0 (microseconds)
 * since the last read. */
#include <stdint.h>
void perf_loop_sample(uint32_t us);
uint32_t perf_loop_max_us(void);   /* returns the maximum and clears it */
#endif
