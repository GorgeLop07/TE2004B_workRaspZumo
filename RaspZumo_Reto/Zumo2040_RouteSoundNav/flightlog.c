#include "flightlog.h"
#include <stdio.h>
#include <string.h>
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include "pico/stdlib.h"

static SemaphoreHandle_t lock;          /* text: Monitor (core 1); track: Control (core 0); reset: Control */
static SemaphoreHandle_t dump_request;  /* key F -> Monitor: an event without data */

static char text[FLIGHT_TEXT_BYTES];    /* ring of "t_ms line\n" */
static uint32_t text_head, text_used;
static flight_rec_t track[FLIGHT_TRACK_MAX];
static int track_head, track_count;
static uint32_t track_skipped, run_start_ms;

void flight_init(void)
{
    lock = xSemaphoreCreateMutex();
    dump_request = xSemaphoreCreateBinary();
    configASSERT(lock && dump_request);
}

void flight_reset(void)
{
    if (xSemaphoreTake(lock, pdMS_TO_TICKS(10)) != pdTRUE) return;   /* a dump is printing: keep the old run */
    text_head = text_used = 0;
    track_head = track_count = 0;
    track_skipped = 0;
    run_start_ms = to_ms_since_boot(get_absolute_time());
    xSemaphoreGive(lock);
}

static bool skip_line(const char *line)
{
    static const char *const noisy[] = { "GOTO ", "LOC ", "RX POSE", "SOUND ", "RUNNING ", "PAUSED_DATA_LOSS " };
    for (unsigned i = 0; i < sizeof noisy / sizeof noisy[0]; ++i)
        if (strncmp(line, noisy[i], strlen(noisy[i])) == 0) return true;
    return false;
}

void flight_text_add(const char *line)
{
    if (skip_line(line)) return;
    char buf[340];
    int n = snprintf(buf, sizeof buf, "%lu %s", (unsigned long)to_ms_since_boot(get_absolute_time()), line);
    if (n <= 0) return;
    if (n >= (int)sizeof buf) n = sizeof buf - 1;
    if (buf[n - 1] != '\n') { if (n < (int)sizeof buf - 1) ++n; buf[n - 1] = '\n'; }
    if (xSemaphoreTake(lock, pdMS_TO_TICKS(5)) != pdTRUE) return;
    for (int i = 0; i < n; ++i) {
        text[text_head] = buf[i];
        text_head = (text_head + 1) % FLIGHT_TEXT_BYTES;
        if (text_used < FLIGHT_TEXT_BYTES) ++text_used;
    }
    xSemaphoreGive(lock);
}

void flight_track_add(const flight_rec_t *rec)
{
    if (xSemaphoreTake(lock, 0) != pdTRUE) { ++track_skipped; return; }   /* the control loop never waits */
    track[track_head] = *rec;
    track_head = (track_head + 1) % FLIGHT_TRACK_MAX;
    if (track_count < FLIGHT_TRACK_MAX) ++track_count;
    xSemaphoreGive(lock);
}

void flight_request_dump(void) { xSemaphoreGive(dump_request); }
bool flight_dump_requested(void) { return xSemaphoreTake(dump_request, 0) == pdTRUE; }

void flight_dump(void)
{
    if (xSemaphoreTake(lock, pdMS_TO_TICKS(100)) != pdTRUE) { printf("Flight recorder busy.\n"); return; }
    printf("#FLIGHT_BEGIN run_start_ms=%lu events_bytes=%lu%s track=%d%s skipped=%lu period_ms=%d\n",
           (unsigned long)run_start_ms, (unsigned long)text_used, text_used == FLIGHT_TEXT_BYTES ? " (full: oldest lost)" : "",
           track_count, track_count == FLIGHT_TRACK_MAX ? " (full: oldest lost)" : "", (unsigned long)track_skipped,
           FLIGHT_TRACK_MS);
    /* events: from the oldest complete line */
    uint32_t start = (text_head + FLIGHT_TEXT_BYTES - text_used) % FLIGHT_TEXT_BYTES, i = 0;
    if (text_used == FLIGHT_TEXT_BYTES) {                     /* wrapped: skip the partial first line */
        while (i < text_used && text[(start + i) % FLIGHT_TEXT_BYTES] != '\n') ++i;
        ++i;
    }
    char line[360];
    int n = 0;
    for (; i < text_used; ++i) {
        char c = text[(start + i) % FLIGHT_TEXT_BYTES];
        if (c == '\n' || n == (int)sizeof line - 1) {
            line[n] = '\0';
            if (n > 0) printf("E,%s\n", line);
            n = 0;
        } else {
            line[n++] = c;
        }
    }
    printf("F,t_ms,state,flags,x,y,th_ddeg,cam_x,cam_y,cam_th_ddeg,cam_age_ms,spread_mm,gray_us\n");
    int first = (track_head + FLIGHT_TRACK_MAX - track_count) % FLIGHT_TRACK_MAX;
    for (int k = 0; k < track_count; ++k) {
        const flight_rec_t *t = &track[(first + k) % FLIGHT_TRACK_MAX];
        printf("F,%lu,%u,%u,%d,%d,%d,%d,%d,%d,%u,%u,%u\n", (unsigned long)t->t_ms, t->state, t->flags, t->x, t->y,
               t->th_ddeg, t->cam_x, t->cam_y, t->cam_th_ddeg, t->cam_age_ms, t->spread_mm, t->gray_us);
        if ((k & 31) == 31) vTaskDelay(pdMS_TO_TICKS(2));    /* let the USB drain */
    }
    printf("#FLIGHT_END\n");
    xSemaphoreGive(lock);
}
