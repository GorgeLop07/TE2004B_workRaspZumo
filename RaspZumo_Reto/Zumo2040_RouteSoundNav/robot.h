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

#define PI_F 3.14159265358979323846f
#define DDEG_TO_RAD (PI_F / 1800.0f)

typedef enum { CAN_MONITOR, RUNNING, PAUSED_DATA_LOSS, SOUND, DONE } route_state_t;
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
    bool have_audio_seq;
    uint8_t last_audio_seq;

    /* wheels */
    drive_t drive;
    bool encoders_ready, encoder_baseline;
    int32_t enc_last_l, enc_last_r;
    odom_t odom;
    float track_drive_mm, track_pivot_mm;

    /* lap / path following */
    path_t path, center_path;
    const path_t *ap;                   /* path being followed (lap or trip to the centre) */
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
void transfer_step(robot_t *r);            /* builds the path to the gray-field centre */

/* sound_mode.c */
void sound_init(robot_t *r);
void sound_begin(robot_t *r);
void sound_step(robot_t *r);

/* console.c */
void console_poll(robot_t *r, bool *button_start);
void console_publish_status(robot_t *r);   /* snapshot for the monitor task */

#endif
