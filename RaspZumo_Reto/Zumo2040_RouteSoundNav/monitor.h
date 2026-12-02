#ifndef MONITOR_H
#define MONITOR_H
/*
 * MonitorTask (FreeRTOS, core 1, lowest application priority): everything that is slow and only for
 * people, so the control task never waits on the USB serial port.
 *  - log_printf(): the control task formats a line into a queue (never blocks; a full queue drops the
 *    line and counts it) and the monitor prints it.
 *  - Once per second: status line from the control task's snapshot (mailbox), CAN bus counters,
 *    loop timing and CPU load per core.
 *  - Key T (binary semaphore from the console): table of every task with its core, priority,
 *    CPU % over the last second and free stack.
 */
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    const char *state, *phase, *audio, *stop_reason;   /* string literals: safe to share */
    bool pose_fresh;
    int16_t x_mm, y_mm, angle_ddeg;
    int32_t can_age_ms;
    int path_idx, path_count;
    float gray_mean;
} control_status_t;

void monitor_init(void);                               /* queues and semaphore, before the scheduler */
void monitor_task(void *params);
void monitor_publish_status(const control_status_t *s);/* control task: newest snapshot (mailbox) */
void monitor_request_table(void);                      /* key T: print the task table once */
void log_printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

#endif
