#include "survey.h"
#include <math.h>
#include <stdio.h>
#include "beep.h"
#include "monitor.h"

#define SURVEY_MAX       200
#define SURVEY_SAMPLES   10      /* camera poses averaged per point */
#define SURVEY_TIMEOUT_MS 3000

static bool active, collecting;
static float pts[SURVEY_MAX][3];  /* x mm, y mm, heading deg */
static int n_pts, n_acc;
static float sx, sy, sc, ss;      /* sums: x, y, cos, sin (heading averaged as a vector) */
static uint32_t collect_start_ms;

bool survey_active(void) { return active; }

void survey_toggle(robot_t *r)
{
    if (r->state != CAN_MONITOR && r->state != DONE) { printf("Survey mode only while idle.\n"); return; }
    active = !active;
    collecting = false;
    if (active) {
        beep(BEEP_START);
        printf("SURVEY mode ON (%d points stored). Put the robot centred on the line, pointing the way it drives,\n"
               "and press button A: it averages %d camera poses and beeps (high = saved, low = no fresh pose).\n"
               "Start at P14, follow the lap in driving order, finish back at P14. Every ~20 cm on straights,\n"
               "every ~4-5 cm on curves. U = undo last, S = dump the points, V = leave survey mode.\n", n_pts, SURVEY_SAMPLES);
    } else {
        printf("SURVEY mode OFF (%d points stored; S dumps them).\n", n_pts);
    }
}

void survey_button(robot_t *r)
{
    if (collecting) return;
    if (!r->pose_fresh || n_pts >= SURVEY_MAX) { beep(BEEP_FAIL); log_printf("Survey: no fresh pose (or list full), point not saved.\n"); return; }
    collecting = true;
    n_acc = 0;
    sx = sy = sc = ss = 0.0f;
    collect_start_ms = to_ms_since_boot(r->now);
}

void survey_step(robot_t *r)
{
    if (!active || !collecting) return;
    if (to_ms_since_boot(r->now) - collect_start_ms > SURVEY_TIMEOUT_MS) {
        collecting = false;
        beep(BEEP_FAIL);
        log_printf("Survey: camera samples stopped, point not saved.\n");
        return;
    }
    if (!r->new_pose_sample || !r->pose_fresh) return;
    float th = r->pose.angle_ddeg * DDEG_TO_RAD;
    sx += r->pose.x_mm; sy += r->pose.y_mm; sc += cosf(th); ss += sinf(th);
    if (++n_acc < SURVEY_SAMPLES) return;
    collecting = false;
    float *p = pts[n_pts++];
    p[0] = sx / n_acc; p[1] = sy / n_acc; p[2] = atan2f(ss, sc) * 180.0f / PI_F;
    beep(BEEP_OK);
    log_printf("SURVEY point %d: x=%.1f y=%.1f heading=%.1f\n", n_pts, (double)p[0], (double)p[1], (double)p[2]);
}

void survey_undo(void)
{
    if (n_pts > 0) --n_pts;
    printf("Survey: last point removed, %d left.\n", n_pts);
}

void survey_dump(void)
{
    printf("#SURVEY_BEGIN points=%d\n", n_pts);
    for (int i = 0; i < n_pts; ++i) printf("S,%d,%.1f,%.1f,%.1f\n", i + 1, (double)pts[i][0], (double)pts[i][1], (double)pts[i][2]);
    printf("#SURVEY_END\n");
}
