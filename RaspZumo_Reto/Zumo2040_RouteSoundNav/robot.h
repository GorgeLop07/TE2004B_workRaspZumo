#ifndef ROBOT_H
#define ROBOT_H
/* All the state of the route follower in one struct, so every module (lap, sound mode,
 * console) receives it as a parameter instead of sharing dozens of locals. */
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include "pico/stdlib.h"
#include "lp_can.h"
#include "route_config.h"
#include "path.h"
#include "runlog.h"
#include "drive.h"
#include "odometry.h"
#include "pose_est.h"
#include "gradient.h"
#include "soundnav.h"
#include "spinscan.h"
#include "graylevel.h"
#include "goto.h"
#include "graymap.h"
#include "locate_task.h"

#define PI_F 3.14159265358979323846f
#define DDEG_TO_RAD (PI_F / 1800.0f)

typedef enum { CAN_MONITOR, RUNNING, PAUSED_DATA_LOSS, SOUND, MAPPING, DONE } route_state_t;
typedef enum { PHASE_LAP, PHASE_CENTER } route_phase_t;
typedef enum { SND_SPIN, SND_LISTEN } sound_phase_t;

typedef struct {
    route_state_t state, paused_from;
    route_phase_t phase;
    absolute_time_t now;
    const char *last_stop_reason;

    /* camera pose received over CAN 0x101 */
    lp_data_t pose;
    bool have_pose, have_sequence, new_pose_sample, pose_fresh;
    uint8_t last_sequence;
    absolute_time_t last_can_rx, last_sequence_progress;
    uint32_t rx_frames, rx_pose_frames;

    /* pose used by the lap: encoders every loop + camera corrections (pose_est.h) */
    pose_est_t est;
    uint32_t last_cam_ms;               /* arrival of the last camera sample used */
    int last_age_ms;                    /* its age (from the Pico, or the default) */

    /* tone command received over CAN 0x102: -1 = go to white, +1 = go to black, 0 = none yet */
    int audio_dir;
    int tone_field;                     /* field of the last tone command (1 white, 2 black)      */
    bool tone_new;                      /* a tone command not served yet by sound mode            */
    bool have_audio_seq;
    uint8_t last_audio_seq;

    /* wheels */
    drive_t drive;
    bool encoders_ready, encoder_baseline;
    int32_t enc_last_l, enc_last_r;
    odom_t odom;
    float track_drive_mm, track_pivot_mm;

    /* lap / path following */
    path_t path;
    const path_t *ap;                   /* path being followed during the lap */
    float route_xy[ROUTE_ORDER_COUNT][2];
    int wp_path_idx[ROUTE_ORDER_COUNT];
    int path_idx, next_wp;
    bool pivoting;
    int lap_cruise, lap_slow_r;         /* adjustable before a lap: + / - and [ / ] */
    float lap_k;
    float turn_gain_left, turn_gain_right; /* ROUTE_TURN_GAIN_LEFT/RIGHT, adjustable with < / > */
    int look_max;                       /* ROUTE_LOOKAHEAD_MAX_MM, adjustable with ( / ) */
    float ramp_k;                       /* x ROUTE_ACCEL/DECEL_PER_MM, adjustable with { / } */
    runlog_t runlog;
    absolute_time_t last_report;
    uint32_t last_log_ms, lap_start_ms;
    int32_t log_enc_l, log_enc_r;       /* encoder ticks since the previous log row */

    /* sound mode */
    sound_phase_t sound_phase;
    soundnav_state_t sound_state;
    grad_window_t gray_window;
    spinscan_t scan;
    float gray_off[GRAY_SENSOR_COUNT];
    float last_gray_mean;
    uint32_t gray_seq_used;             /* last sampler sequence consumed */
    uint32_t spin_start_ms, next_ctl_ms, last_print_ms;
    float spin_theta0, spin_last_theta, cam_total, cam_last;
    int cam_samples;
    bool cam_have_last;
    bool spin_request;                  /* key Z: do the calibration turn even in point mode */

    /* drive to a point (goto.c): the centre after the lap, then the tone targets */
    goto_state_t nav;
    int pivot_boost;                    /* extra pivot PWM while a turn in place is not turning */
    uint32_t pivot_ref_ms;
    float pivot_ref_th;
    float gray_target[3][2];            /* 0 centre, 1 white, 2 black (camera mm); keys 0 / 1 / 2 re-record */
    float gray_ref_us[3];               /* mean reading expected at each one (0 = unknown) */
    int nav_field;                      /* target being driven to (1 / 2), 0 = none */
    bool nav_paused;                    /* waiting for the camera after GRAY_DEAD_RECKON_MS */
    bool measuring;                     /* arrived: averaging the gray reading at the target */
    int meas_n;
    float meas_sum, arrive_mm;

    /* camera-less localization (key L): encoders + gyro + gray map, particle filter on core 1 */
    bool blind;                         /* goto steers on the filter, the camera is only logged */
    bool blind_gray;                    /* ... and the filter uses the gray map */
    loc_pose_t loc;                     /* newest estimate from the Locate task */
    bool gyro_ok;
    float gyro_bias_dps, gyro_dth;      /* bias, heading change in this control pass (rad) */
    uint32_t gyro_last_us, still_since_ms, last_loc_print_ms;
    int32_t pass_dl, pass_dr;           /* encoder ticks in this control pass */
    float gyro_total_rad, odo_total_rad;   /* integrated since L: gyro vs encoders (for the log) */

    /* gray-field survey (key M): zigzag points, next one, next sample time */
    float map_wp[GRAYMAP_MAX_WP][2];
    int map_n, map_i, map_stalls;
    uint32_t map_anchor_ms;
    float map_anchor[3];                /* pose at the last real progress (stall detection) */

    /* requests raised by the console, served by the state machine in the same pass */
    bool start_request, transfer_request, begin_sound;
    bool tone_start;                 /* the start tone was heard while idle: acts like pressing B */
} robot_t;

static inline int32_t wrap_ddeg(int32_t a)
{
    while (a > 1800) a -= 3600;
    while (a < -1800) a += 3600;
    return a;
}

static inline float wrap_rad(float a)
{
    while (a > PI_F) a -= 2.0f * PI_F;
    while (a < -PI_F) a += 2.0f * PI_F;
    return a;
}

/* Pose used to steer: the camera-less filter in blind mode, otherwise the camera + encoder estimate. */
static inline void robot_pose(const robot_t *r, float *x, float *y, float *th)
{
    if (r->blind && r->loc.valid) { *x = r->loc.x; *y = r->loc.y; *th = r->loc.th; }
    else pose_est_get(&r->est, x, y, th);
}

static inline float dist_to(const lp_data_t *p, float x, float y)
{
    return hypotf((float)p->x_mm - x, (float)p->y_mm - y);
}

const char *state_name(route_state_t s);

/* lap.c */
extern const pose_est_params_t lap_est_params;
bool lap_init(robot_t *r);                 /* builds the path; false if it does not fit */
const char *lap_path_kind(void);           /* surveyed or geometric path */
void lap_request_start(robot_t *r);        /* checks the start conditions and starts the lap */
void lap_step(robot_t *r);                 /* RUNNING / PAUSED_DATA_LOSS */
void transfer_step(robot_t *r);            /* starts the drive to the gray-field centre */
/* One drive-to-point control pass on the pose estimate (r->nav): wheel PI, motors, progress line.
 * True on the pass it arrives (motors already stopped). */
bool goto_tick(robot_t *r, float cruise, float capture_mm, const char *label, goto_out_t *out);

/* sound_mode.c */
void sound_init(robot_t *r);
void sound_begin(robot_t *r);
void sound_step(robot_t *r);
void sound_record_target(robot_t *r, int which);   /* keys 0 / 1 / 2: centre / white / black target here */
void graymap_begin(robot_t *r);            /* key M: start the gray-field survey */
void graymap_step(robot_t *r);             /* MAPPING: drive the zigzag and store samples */
void graymap_dump(void);                   /* key J: samples as CSV */
void graymap_resume(robot_t *r);           /* key N: go on from where the survey stopped */
void blind_toggle(robot_t *r, bool use_gray); /* keys L / O: camera-less localization on / off */
void blind_set(robot_t *r, bool on, bool use_gray, bool from_estimate); /* from_estimate: start from the pose estimate */
void blind_report(robot_t *r);             /* blind mode: estimate vs camera every 500 ms */

/* console.c */
void console_poll(robot_t *r, bool *button_start);
void console_publish_status(robot_t *r);   /* snapshot for the monitor task */

#endif
