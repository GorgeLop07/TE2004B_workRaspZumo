#include "drive.h"
#include <math.h>
#include <stdlib.h>
#include "motors.h"
#include "route_config.h"

int32_t drive_clamp(int32_t v)
{
    if (v > ROUTE_MAX_SPEED) return ROUTE_MAX_SPEED;
    if (v < -ROUTE_MAX_SPEED) return -ROUTE_MAX_SPEED;
    return v;
}

static void clear_trim(drive_t *d)
{
    d->trim_l = d->trim_r = 0;
    d->integ_l = d->integ_r = 0.0f;
}

static void add_request(drive_t *d)
{
    d->req_sum_l += d->req_l;
    d->req_sum_r += d->req_r;
    ++d->req_n;
}

void drive_stop(drive_t *d)
{
    d->req_l = d->req_r = d->cmd_l = d->cmd_r = 0;
    motors_set_speeds(0, 0);
}

void drive_reset(drive_t *d, absolute_time_t now)
{
    drive_stop(d);
    clear_trim(d);
    d->win_l = d->win_r = 0;
    d->req_sum_l = d->req_sum_r = 0.0f;
    d->req_n = 0;
    d->active = false;
    d->last_fb = now;
}

void drive_add_ticks(drive_t *d, int32_t dl, int32_t dr)
{
    d->win_l += dl;
    d->win_r += dr;
}

/* req: mean request over the interval; scale: interval / 100 ms. The integral grows by the tick error
 * (the same per second whatever the period); the proportional term uses the error per 100 ms so its
 * strength does not depend on the period either. */
static void update_one(float req, int32_t ticks, float scale, float *integ, int32_t *trim)
{
    if (fabsf(req) < 0.5f) { *integ = 0.0f; *trim = 0; return; }
    int dir = req < 0 ? -1 : 1;
    float error = fabsf(req) * ROUTE_ENCODER_TICKS_PER_PWM_100MS * scale - ticks * dir;
    *integ += error;
    if (*integ > ROUTE_ENCODER_MAX_INTEGRAL) *integ = ROUTE_ENCODER_MAX_INTEGRAL;
    if (*integ < -ROUTE_ENCODER_MAX_INTEGRAL) *integ = -ROUTE_ENCODER_MAX_INTEGRAL;
    float t = ROUTE_ENCODER_KP * error / scale + ROUTE_ENCODER_KI * *integ;
    if (t > ROUTE_ENCODER_MAX_TRIM) t = ROUTE_ENCODER_MAX_TRIM;
    if (t < -ROUTE_ENCODER_MAX_TRIM) t = -ROUTE_ENCODER_MAX_TRIM;
    *trim = (int32_t)lroundf(t);
}

void drive_feedback(drive_t *d, absolute_time_t now, int32_t *win_l, int32_t *win_r)
{
    if (win_l) *win_l = d->win_l;
    if (win_r) *win_r = d->win_r;
    if (d->active) {
        int32_t ms = (int32_t)(absolute_time_diff_us(d->last_fb, now) / 1000);
        if (ms > 0 && ms <= 500) {
            float scale = ms / 100.0f;
            float ml = d->req_n ? d->req_sum_l / d->req_n : (float)d->req_l;
            float mr = d->req_n ? d->req_sum_r / d->req_n : (float)d->req_r;
            update_one(ml, d->win_l, scale, &d->integ_l, &d->trim_l);
            update_one(mr, d->win_r, scale, &d->integ_r, &d->trim_r);
        }
    } else {
        d->active = true;
    }
    d->win_l = d->win_r = 0;
    d->req_sum_l = d->req_sum_r = 0.0f;
    d->req_n = 0;
    d->last_fb = now;
}

static int32_t with_trim(int32_t cmd, int32_t trim)
{
    if (cmd == 0) return 0;
    int dir = cmd < 0 ? -1 : 1;
    int mag = abs(cmd) + trim;
    return drive_clamp(dir * (mag < 0 ? 0 : mag));
}

void drive_command(drive_t *d, int32_t want_l, int32_t want_r)
{
    d->req_l = drive_clamp(want_l);
    d->req_r = drive_clamp(want_r);
    /* Feedforward for the weaker left motor; the PI trim corrects only the residual. */
    d->cmd_l = with_trim((int32_t)lroundf(d->req_l * ROUTE_LEFT_MOTOR_COMP), d->trim_l);
    d->cmd_r = with_trim(d->req_r, d->trim_r);
    add_request(d);
    motors_set_speeds(d->cmd_l, d->cmd_r);
}

void drive_pivot(drive_t *d, int32_t l, int32_t r)
{
    d->req_l = d->cmd_l = l;     /* static friction needs the full PWM: no trim */
    d->req_r = d->cmd_r = r;
    clear_trim(d);
    add_request(d);
    motors_set_speeds(l, r);
}
