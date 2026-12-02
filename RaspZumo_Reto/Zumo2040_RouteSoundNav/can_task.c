#include "can_task.h"
#include <stdio.h>
#include "task.h"
#include "pico/stdlib.h"
#include "audio_can.h"

#define CAN_PERIOD_MS         5      /* polled: the INT pin would need GP12, which is the left encoder */
#define CAN_MAX_FRAMES_PASS   8      /* bound the work of one pass */

QueueHandle_t can_pose_mailbox;
QueueHandle_t can_audio_queue;
QueueHandle_t can_tx_queue;
QueueHandle_t can_diag_mailbox;

void can_task_init(void)
{
    can_pose_mailbox = xQueueCreate(1, sizeof(pose_msg_t));
    can_audio_queue  = xQueueCreate(4, sizeof(can_frame_t));
    can_tx_queue     = xQueueCreate(2, sizeof(can_frame_t));
    can_diag_mailbox = xQueueCreate(1, sizeof(can_diag_t));
    configASSERT(can_pose_mailbox && can_audio_queue && can_tx_queue && can_diag_mailbox);
}

void can_task(void *params)
{
    (void)params;
    can_diag_t d = {0};
    uint32_t last_err_ms = 0;
    TickType_t last_wake = xTaskGetTickCount();

    while (true) {
        uint32_t t0 = time_us_32();
        can_frame_t f;
        for (int n = 0; n < CAN_MAX_FRAMES_PASS && mcp2515_read_message(&f); ++n) {
            ++d.frames;
            lp_data_t pose;
            if (lp_unpack(&f, &pose)) {
                pose_msg_t m = { .pose = pose, .rx_us = time_us_64() };
                xQueueOverwrite(can_pose_mailbox, &m);            /* replaces an unread older pose */
                ++d.pose_frames;
            } else if (f.id == AUDIO_CAN_ID) {
                ++d.audio_frames;
                if (xQueueSend(can_audio_queue, &f, 0) != pdTRUE) ++d.audio_dropped;   /* never block the bus reader */
            } else {
                ++d.other_frames;
            }
        }
        while (xQueueReceive(can_tx_queue, &f, 0) == pdTRUE) {
            bool ok = mcp2515_send_message(&f);                    /* waits up to 10 ms for the ACK, with vTaskDelay */
            printf("TX ID=0x%03X %s\n", (unsigned)f.id, ok ? "sent" : "failed (no CAN ACK or MCP2515 TX error)");
        }
        uint32_t now_ms = to_ms_since_boot(get_absolute_time());
        if (now_ms - last_err_ms >= 1000) {
            last_err_ms = now_ms;
            mcp2515_read_errors(&d.err);
            if (d.err.eflg & 0xC0) ++d.rx_overflows;
        }
        uint32_t dt = time_us_32() - t0;
        if (dt > d.loop_max_us) d.loop_max_us = dt;
        xQueueOverwrite(can_diag_mailbox, &d);

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(CAN_PERIOD_MS));
    }
}
