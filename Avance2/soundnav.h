#ifndef SOUNDNAV_H
#define SOUNDNAV_H

#include <stdbool.h>

/*
 * "Sound mode" steering on the gray field. The tone decides the direction:
 * +1 = toward the darker side, -1 = toward the lighter side. The gradient
 * (gx, gy: gray value per mm in camera coordinates, from gradient.c) says
 * where "darker" is; this module turns it into wheel commands.
 *
 * A small weaving term keeps the robot sampling slightly sideways, otherwise
 * driving straight would never reveal the sideways slope of the field.
 * The field edge is a soft limit: the robot never drives outward past it, but
 * it can turn and come back when a different tone arrives.
 * Pure C: tested on the PC against a simulated radial field.
 */

typedef struct {
    float speed;             /* PWM while driving                       */
    float kp;                /* PWM of turn per 0.1 deg of heading error */
    float max_turn;          /* PWM                                      */
    float pivot_speed;       /* PWM, turning in place                    */
    float pivot_enter_deg;   /* start pivoting above this error          */
    float pivot_exit_deg;    /* resume driving below this error          */
    float weave_pwm;         /* amplitude of the sideways weave          */
    float weave_period_s;
    float grad_min;          /* gray units/mm below which the gradient is noise */
    float smooth;            /* 0..1, weight of the new direction        */
    float center_x, center_y; /* field centre, mm                        */
    float half_size;         /* half the field side, mm                  */
    float margin;            /* keep the robot centre this far inside    */
} soundnav_params_t;

typedef struct {
    float dir_x, dir_y;  /* smoothed unit vector of the desired direction */
    bool have_dir;
    bool pivoting;
    float last_gx, last_gy; /* last gradient that was strong enough; reused while parked */
    bool have_grad;
} soundnav_state_t;

typedef struct {
    int left, right;
    float desired_deg;   /* direction being followed, degrees (0 = +X, CCW) */
    float error_deg;     /* desired - heading                               */
    bool pivoting;
    bool at_edge;        /* forward motion blocked by the field edge        */
    bool using_gradient; /* false: gradient too weak, holding last direction */
} soundnav_out_t;

void soundnav_reset(soundnav_state_t *s);

/* heading_deg: camera heading (0 = +X, CCW). direction: +1 darker, -1 lighter.
 * grad_ok false = no estimate yet (hold heading). */
void soundnav_step(const soundnav_params_t *p, soundnav_state_t *s, float time_s,
                   float x, float y, float heading_deg,
                   bool grad_ok, float gx, float gy, int direction,
                   soundnav_out_t *out);

#endif
