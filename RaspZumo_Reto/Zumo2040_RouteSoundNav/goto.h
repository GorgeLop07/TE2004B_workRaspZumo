#ifndef GOTO_H
#define GOTO_H
/*
 * Drive to one point (x, y) on the pose estimate: turn in place toward it if it is far off the
 * heading, then follow an arc to it, slowing down near it. Used for the trip from the end of the lap
 * to the gray-field centre and for the tone targets inside the gray field.
 *
 * Unlike the lap there is no reference path, so there is no "too far from the path" stop: the robot
 * just keeps aiming at the target from wherever the estimate says it is.
 * No Pico dependencies (PC-testable).
 */
#include <stdbool.h>

typedef struct {
    float cruise;            /* PWM far from the target                       */
    float min_speed;         /* PWM at the target                             */
    float slow_mm;           /* start slowing down this far from the target   */
    float capture_mm;        /* arrived when closer than this                 */
    float pivot_speed;       /* PWM, turning in place                         */
    float align_enter_deg;   /* turn in place above this heading error        */
    float align_exit_deg;    /* ...until the error is below this              */
    float look_min_mm;       /* the arc curvature uses at least this distance  */
    float max_curvature;     /* 1/mm                                          */
    float track_mm;          /* wheel distance used to split the curvature    */
    float turn_gain_left, turn_gain_right;
    float line_look_mm;      /* line mode: aim this far ahead on the line (0 = 100 mm) */
} goto_params_t;

typedef struct {
    float tx, ty;            /* target, mm                                     */
    bool active, aligning;
    float best_mm;           /* closest the robot has been to the target       */
    bool line;               /* follow the segment (ax, ay) -> target          */
    float ax, ay;
} goto_state_t;

typedef struct {
    int left, right;         /* PWM requests                                   */
    bool pivot;              /* turning in place: send without the encoder trim */
    bool arrived;
    float dist_mm, err_deg;  /* distance and heading error to the target       */
} goto_out_t;

void goto_start(goto_state_t *s, float tx, float ty);
/* Line mode: drive along the segment from (ax, ay) to (tx, ty), steering back onto it (pure pursuit on
 * the segment), instead of aiming straight at the end from wherever the robot is. Used for the survey
 * lanes so they come out straight and evenly spaced. Arrives when its progress along the segment
 * reaches the end (minus the capture radius). */
void goto_start_line(goto_state_t *s, float ax, float ay, float tx, float ty);
/* x, y in mm and theta in radians (0 = +X, CCW). When `arrived` is set the state turns inactive
 * and left = right = 0. */
void goto_step(const goto_params_t *p, goto_state_t *s, float x, float y, float theta, goto_out_t *out);

#endif
