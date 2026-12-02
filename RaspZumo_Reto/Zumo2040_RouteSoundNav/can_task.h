#ifndef CAN_TASK_H
#define CAN_TASK_H
/*
 * CanTask (FreeRTOS, core 0): the only task that touches the SPI bus and the MCP2515, so the
 * peripheral needs no mutex. Every 5 ms it drains the receive buffers and hands each frame to the
 * task that needs it, with the mechanism that matches the data:
 *   pose  (0x101) -> mailbox (queue of 1, xQueueOverwrite): only the newest pose matters
 *   tones (0x102) -> FIFO queue: events, none may be lost
 *   frames to send <- FIFO queue from the other tasks
 *   bus counters  -> mailbox for the monitor
 */
#include <stdint.h>
#include "FreeRTOS.h"
#include "queue.h"
#include "mcp2515.h"
#include "lp_can.h"

typedef struct {
    lp_data_t pose;
    uint64_t rx_us;              /* when the frame was read out of the MCP2515 (hardware timer) */
} pose_msg_t;

typedef struct {
    uint32_t frames, pose_frames, audio_frames, other_frames, audio_dropped;
    uint32_t loop_max_us;        /* longest CanTask pass since boot */
    uint32_t rx_overflows;       /* seconds in which a receive buffer overflowed (a frame was lost) */
    mcp2515_errors_t err;        /* TEC, REC, EFLG, read every second */
} can_diag_t;

extern QueueHandle_t can_pose_mailbox;
extern QueueHandle_t can_audio_queue;
extern QueueHandle_t can_tx_queue;
extern QueueHandle_t can_diag_mailbox;

void can_task_init(void);        /* creates the queues (before the scheduler starts) */
void can_task(void *params);

#endif
