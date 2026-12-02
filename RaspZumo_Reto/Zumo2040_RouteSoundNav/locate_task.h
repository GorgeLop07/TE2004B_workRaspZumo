#ifndef LOCATE_TASK_H
#define LOCATE_TASK_H
/*
 * LocateTask (FreeRTOS, core 1): runs the camera-less particle filter (localize.h). The filter costs a
 * few ms per pass on a core without FPU, so it lives next to the Gray task on core 1 and the 10 ms
 * control loop on core 0 never waits for it.
 *   Control -> Locate: odometry FIFO queue (one item per control pass: distance, heading change)
 *   Control -> Locate: start / stop request (queue of 1, overwrite)
 *   Gray    -> Locate: latest sample, through the sampler mutex
 *   Locate  -> Control: pose mailbox (queue of 1, overwrite): only the newest estimate matters
 */
#include <stdbool.h>
#include <stdint.h>
#include "FreeRTOS.h"
#include "queue.h"

typedef struct {
    float ds_mm, dth_rad;        /* motion during one control pass                   */
    bool pivot;                  /* turning in place                                 */
    bool gyro;                   /* dth comes from the gyro (low noise), not the encoders */
} loc_odom_t;

typedef struct {
    bool active;
    bool use_gray;               /* false: encoders + gyro only (to compare) */
    float x, y, th, sigma_xy, sigma_th;
} loc_cmd_t;

typedef struct {
    bool valid;
    float x, y, th;              /* estimate (mm, mm, rad)                           */
    float spread_mm, ess;        /* how much the particles disagree / how many count */
    uint32_t updates, resamples, dropped, pass_max_us;
} loc_pose_t;

extern QueueHandle_t loc_odom_queue;
extern QueueHandle_t loc_cmd_mailbox;
extern QueueHandle_t loc_pose_mailbox;

void locate_init(void);          /* queues, before the scheduler */
void locate_task(void *params);

#endif
