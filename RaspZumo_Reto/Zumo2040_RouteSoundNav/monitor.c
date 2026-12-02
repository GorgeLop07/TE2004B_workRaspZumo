#include "monitor.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"
#include "pico/stdlib.h"
#include "can_task.h"
#include "sampler.h"
#include "perf.h"
#include "flightlog.h"

#define LOG_LINE      320
#define LOG_DEPTH     12
#define MAX_TASKS     12

static QueueHandle_t log_queue;          /* lines from any task -> monitor (FIFO: keep order) */
static QueueHandle_t status_mailbox;     /* newest control snapshot (queue of 1, overwrite)   */
static SemaphoreHandle_t table_request;  /* key T: an event without data -> binary semaphore  */
static volatile uint32_t log_dropped;    /* only written by the producers on core 0           */

uint32_t rtos_runtime_us(void) { return time_us_32(); }   /* run-time stats clock (FreeRTOSConfig.h) */

void monitor_init(void)
{
    log_queue = xQueueCreate(LOG_DEPTH, LOG_LINE);
    status_mailbox = xQueueCreate(1, sizeof(control_status_t));
    table_request = xSemaphoreCreateBinary();
    configASSERT(log_queue && status_mailbox && table_request);
}

void log_printf(const char *fmt, ...)
{
    char line[LOG_LINE];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(line, sizeof line, fmt, ap);
    va_end(ap);
    if (xTaskGetSchedulerState() != taskSCHEDULER_RUNNING) { fputs(line, stdout); return; }
    if (xQueueSend(log_queue, line, 0) != pdTRUE) ++log_dropped;   /* never make the caller wait */
}

void monitor_publish_status(const control_status_t *s) { xQueueOverwrite(status_mailbox, s); }
void monitor_request_table(void) { xSemaphoreGive(table_request); }

/* ---- CPU time per task over the last window (run-time stats deltas) ---- */
typedef struct { TaskHandle_t h; uint32_t runtime; } prev_t;
static TaskStatus_t tasks[MAX_TASKS];
static float task_pct[MAX_TASKS];
static prev_t prev[MAX_TASKS];
static int n_tasks, n_prev;
static uint32_t prev_wall;

static void sample_cpu(float *core0, float *core1, float *idle)
{
    n_tasks = (int)uxTaskGetSystemState(tasks, MAX_TASKS, NULL);
    uint32_t now = rtos_runtime_us(), wall = now - prev_wall;
    prev_wall = now;
    *core0 = *core1 = *idle = 0.0f;
    for (int i = 0; i < n_tasks; ++i) {
        uint32_t before = tasks[i].ulRunTimeCounter;           /* new task: count from now */
        for (int j = 0; j < n_prev; ++j)
            if (prev[j].h == tasks[i].xHandle) { before = prev[j].runtime; break; }
        task_pct[i] = wall ? 100.0f * (float)(tasks[i].ulRunTimeCounter - before) / (float)wall : 0.0f;
        if (strncmp(tasks[i].pcTaskName, "IDLE", 4) == 0) *idle += task_pct[i];
        else if (tasks[i].uxCoreAffinityMask == (1u << 0)) *core0 += task_pct[i];
        else if (tasks[i].uxCoreAffinityMask == (1u << 1)) *core1 += task_pct[i];
    }
    n_prev = n_tasks;
    for (int i = 0; i < n_tasks; ++i) { prev[i].h = tasks[i].xHandle; prev[i].runtime = tasks[i].ulRunTimeCounter; }
}

static void print_table(void)
{
    printf("[TASKS] %-12s %4s %4s %7s %10s\n", "name", "core", "prio", "cpu%", "free stack");
    for (int i = 0; i < n_tasks; ++i) {
        UBaseType_t m = tasks[i].uxCoreAffinityMask;
        const char *core = m == (1u << 0) ? "0" : m == (1u << 1) ? "1" : "any";
        printf("[TASKS] %-12s %4s %4lu %6.1f%% %6lu words\n", tasks[i].pcTaskName, core,
               (unsigned long)tasks[i].uxCurrentPriority, (double)task_pct[i],
               (unsigned long)tasks[i].usStackHighWaterMark);
    }
}

void monitor_task(void *params)
{
    (void)params;
    char line[LOG_LINE];
    TickType_t next = xTaskGetTickCount() + pdMS_TO_TICKS(1000);
    int boot_table = 5;                                       /* print the table once, 5 s after boot */
    prev_wall = rtos_runtime_us();

    while (true) {
        TickType_t now = xTaskGetTickCount();
        TickType_t wait = (int32_t)(next - now) > 0 ? next - now : 0;
        if (xQueueReceive(log_queue, line, wait) == pdTRUE) { fputs(line, stdout); flight_text_add(line); continue; }

        next += pdMS_TO_TICKS(1000);                          /* one status line per second */
        float c0, c1, idle;
        sample_cpu(&c0, &c1, &idle);
        control_status_t s = {0};
        bool have = xQueuePeek(status_mailbox, &s, 0) == pdTRUE;
        can_diag_t d = {0};
        xQueuePeek(can_diag_mailbox, &d, 0);
        sampler_stats_t ss;
        sampler_stats(&ss);
        if (have)
            printf("[%s] CAN=%s frames=%lu age=%ldms | x=%d y=%d ang=%.1f | idx=%d/%d %s audio=%s gray=%.0f | "
                   "ctl loop max=%luus period max=%luus | gray reads=%lu max=%luus | TEC=%u REC=%u EFLG=0x%02X rx overflows=%lu | "
                   "CPU core0=%.1f%% core1=%.1f%% idle=%.0f%% | log drops=%lu | stop=%s\n",
                   s.state, s.pose_fresh ? "fresh" : "stale", (unsigned long)d.frames, (long)s.can_age_ms,
                   s.x_mm, s.y_mm, s.angle_ddeg / 10.0f, s.path_idx, s.path_count, s.phase, s.audio, (double)s.gray_mean,
                   (unsigned long)perf_loop_max_us(), (unsigned long)perf_period_max_us(),
                   (unsigned long)ss.samples, (unsigned long)ss.max_read_us,
                   d.err.tec, d.err.rec, d.err.eflg, (unsigned long)d.rx_overflows, (double)c0, (double)c1, (double)idle,
                   (unsigned long)log_dropped, s.stop_reason);
        if (d.frames == 0)
            printf("  No CAN frames at all: check MCP2515 wiring, CANH/CANL, 500 kbps, and that the Pico 2 W is on.\n");
        if (flight_dump_requested()) flight_dump();
        if (xSemaphoreTake(table_request, 0) == pdTRUE || (boot_table > 0 && --boot_table == 0))
            print_table();
    }
}
