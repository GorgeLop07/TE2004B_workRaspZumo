/* Host stub of pico/stdlib.h: only the time functions drive.c needs. */
#ifndef STUB_STDLIB_H
#define STUB_STDLIB_H
#include <stdint.h>
typedef int64_t absolute_time_t;
static inline int64_t absolute_time_diff_us(absolute_time_t a, absolute_time_t b) { return b - a; }
#endif
