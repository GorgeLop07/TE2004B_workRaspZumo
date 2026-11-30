#ifndef RUNLOG_H
#define RUNLOG_H

#include <stdint.h>
#include <stdio.h>

/*
 * In-RAM log of one run (one sample per new camera pose), dumped as CSV over
 * USB serial after the lap. Rows start with "L," so the analysis script can
 * ignore the rest of the console output. Nothing is written while the robot
 * moves, so logging does not disturb the control loop.
 */

#define RUNLOG_CAPACITY 2400 /* 2 minutes at 20 Hz, ~96 KB of RAM */

typedef struct {
    uint32_t t_ms;       /* time since boot                              */
    int16_t x_mm, y_mm;  /* camera pose                                  */
    int16_t angle_ddeg;  /* camera heading, 0.1 deg                      */
    uint8_t seq;         /* camera sequence byte                         */
    uint8_t pivoting;
    uint16_t path_idx;
    float xte_mm;        /* signed cross-track, + = left of the path     */
    int16_t alpha_ddeg;  /* heading error toward the lookahead point     */
    float curvature;     /* commanded curvature, 1/mm                    */
    int16_t speed;       /* path speed at this point (PWM)               */
    int16_t cmd_left, cmd_right;   /* PWM sent to the motors             */
    int16_t enc_left, enc_right;   /* encoder ticks since previous sample*/
    int16_t trim_left, trim_right; /* encoder trim applied               */
} runlog_sample_t;

typedef struct {
    runlog_sample_t s[RUNLOG_CAPACITY];
    int count;
    int dropped;
} runlog_t;

static inline void runlog_reset(runlog_t *l) { l->count = 0; l->dropped = 0; }

static inline void runlog_add(runlog_t *l, const runlog_sample_t *s)
{
    if (l->count < RUNLOG_CAPACITY) l->s[l->count++] = *s;
    else ++l->dropped;
}

/* meta: free text (parameters) written as a comment line. */
static inline void runlog_dump(const runlog_t *l, const char *meta)
{
    printf("#LOG_BEGIN samples=%d dropped=%d\n", l->count, l->dropped);
    printf("#META %s\n", meta);
    printf("L,t_ms,x_mm,y_mm,angle_ddeg,seq,pivot,path_idx,xte_mm,alpha_ddeg,"
           "curvature,speed,cmd_l,cmd_r,enc_l,enc_r,trim_l,trim_r\n");
    for (int i = 0; i < l->count; ++i) {
        const runlog_sample_t *s = &l->s[i];
        printf("L,%lu,%d,%d,%d,%u,%u,%u,%.1f,%d,%.6f,%d,%d,%d,%d,%d,%d,%d\n",
               (unsigned long)s->t_ms, s->x_mm, s->y_mm, s->angle_ddeg,
               s->seq, s->pivoting, s->path_idx, (double)s->xte_mm,
               s->alpha_ddeg, (double)s->curvature, s->speed,
               s->cmd_left, s->cmd_right, s->enc_left, s->enc_right,
               s->trim_left, s->trim_right);
    }
    printf("#LOG_END\n");
}

#endif
