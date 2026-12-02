#ifndef ROUTE_CONFIG_H
#define ROUTE_CONFIG_H

#include <stdbool.h>
#include <stdint.h>

/*
 * Coordinates are camera marker coordinates in millimetres (camera frame, marker at the robot).
 * Angle is in tenths of a degree, zero along +X, positive counterclockwise.
 */

#define ROUTE_WAYPOINT_COUNT         14
#define ROUTE_ORDER_COUNT            15

/* Conservative initial settings. Tune only after reliable full laps. */
#define ROUTE_START_RADIUS_MM        120
#define ROUTE_SEQUENCE_TIMEOUT_MS    300
#define ROUTE_CAN_TIMEOUT_MS         300
#define ROUTE_LOOP_PERIOD_MS         10
#define ROUTE_MAX_SPEED              6000 /* PWM cap (motor library maximum). Was 5500: the outer wheel in the tight
                                             U-turns asked for ~5650 and both wheels were scaled down */

/* Path = exact straight runs + semicircular U-turns + corner arcs (see path.h) + pure pursuit.
 * Speeds are motor PWM units, like the previous cruise/near speeds. */
#define ROUTE_PATH_SPACING_MM        15.0f /* distance between path samples   */
#define ROUTE_CORNER_RADIUS_MM       80.0f /* radius of the two rounded corners of the bottom rectangle (measure on the track) */
#define ROUTE_SPEED_REF              2500  /* reference speed the curve settings below were tuned for; they scale with cruise / this */
#define ROUTE_CRUISE_SPEED           5500  /* default lap cruise on straights (+ / - keys adjust it before A). Laps J/K */
#define ROUTE_LAP_CRUISE_LIMIT      5500  /* highest lap cruise reachable with + (the outer wheel in curves needs headroom) */
#define ROUTE_MIN_SPEED               1300  /* tightest curves (must still move)*/
#define ROUTE_SLOW_RADIUS_MM          400  /* reduce speed below this radius. Lap J (400): 18.6 s, cross-track mean 12.5 /
                                              max 32 mm; lap K (275): 18.1 s but 13.9 / 42 mm. 400 keeps the robot on the line. [ / ] adjust */
#define ROUTE_DECEL_PER_MM           12.0f /* PWM lost per mm before a curve (x cruise/2500). Was 6: 35 % of lap F was spent
                                              in gentle ramps (~440 mm/s2); sim 21.5 -> 20.1 s. { / } scale both */
#define ROUTE_ACCEL_PER_MM           10.0f /* PWM gained per mm after a curve (was 5) */
#define ROUTE_END_SPEED               1000
#define ROUTE_LOOKAHEAD_MIN_MM        80  /* pure-pursuit lookahead range     */
#define ROUTE_LOOKAHEAD_MAX_MM        140  /* straight lookahead at cruise 5000 = 80 + 2 x (140 - 80) = 200 mm. Was 200 (320 mm):
                                              straights drifted 30-40 mm. ( / ) adjust */
#define ROUTE_TRACK_WIDTH_MM          98.0f /* distance between wheel centres  */
#define ROUTE_TURN_GAIN_LEFT          1.10f /* wheel speed difference x this, left turns (CCW): measured 1.10-1.13 of the
                                               commanded curvature (the stronger right motor is the outer one) */
#define ROUTE_TURN_GAIN_RIGHT         1.20f /* right turns (CW): measured 0.80-0.82 (weaker left motor outside, track slip).
                                               Lap E (surveyed path, 0.97/1.18 gave 0.88/1.03). Lap L tried 1.12: right curves
                                               centred but straights 16 mm off on average, worse overall than 1.20 (lap K).
                                               < / > adjust both */
#define ROUTE_SEARCH_WINDOW_PTS       40   /* forward search for closest point */
#define ROUTE_LOST_DISTANCE_MM        350  /* farther than this from the path: stop */
#define ROUTE_MAX_CURVATURE        0.030f /* 1/mm cap on commanded curvature (R >= 33 mm) */
#define ROUTE_PIVOT_SPEED            1150
#define ROUTE_PIVOT_ENTER_DDEG        900  /* lookahead more than 90 deg off: pivot */
#define ROUTE_PIVOT_EXIT_DDEG         300

/* Expected encoder counts per PWM unit over a 100 ms control interval. */
#define ROUTE_ENCODER_TICKS_PER_PWM_100MS 0.068f /* measured on straights, laps F/G: left 0.066, right 0.069 (battery
                                                   dependent). Was 0.057: the PI held ~-240 PWM of trim all the time */
#define ROUTE_LEFT_MOTOR_COMP         1.045f /* left PWM x this so both motors give the same speed for the same
                                              request (left/right 0.95); the PI only trims what is left */
#define ROUTE_ENCODER_KP              1.5f
#define ROUTE_ENCODER_KI              0.10f
#define ROUTE_ENCODER_MAX_TRIM        500
#define ROUTE_ENCODER_MAX_INTEGRAL    2500
#define ROUTE_WHEEL_PERIOD_MS          50  /* wheel-speed PI period during the lap */

/* Pose estimate between camera samples (pose_est.h): the lap is steered every loop from the encoders,
 * corrected by each camera sample at the time the camera took it. Values fitted from the cruise-5000
 * lap log of 2026-12-01 (host_test/lap_baseline_5000.txt): camera 240-260 ms behind, 0.1275 mm/tick,
 * effective track 102 mm while driving. */
#define ROUTE_EST_MM_PER_TICK       0.1275f
#define ROUTE_EST_TRACK_MM          115.0f /* was 102; 115, gain_xy 0.9, gain_th 0.5 and +50 ms age: replay of laps H and I
                                              (host_test) halves the camera innovation, median 8.2 -> 3.7 mm */
#define ROUTE_EST_GAIN_XY             0.9f /* fraction of the camera error applied per sample (was 0.5) */
#define ROUTE_EST_GAIN_TH             0.5f /* camera heading has 1 deg resolution: lower gain (was 0.3) */
#define ROUTE_EST_JUMP_MM           150.0f /* larger error: restart the estimate at the camera pose */
#define ROUTE_CAMERA_LATENCY_MS       250  /* pose age when the Pico does not send it (older Pico firmware) */
#define ROUTE_CAN_RX_DELAY_MS           5  /* a frame waits in the MCP2515 up to one 10 ms loop */
#define ROUTE_CAMERA_AGE_BIAS_MS       50  /* the age sent by the Pico is short by ~40-60 ms (best fit of the lap replay) */
#define ROUTE_DEAD_RECKON_MS          700  /* the lap continues on the encoders this long without a camera sample */
#define ROUTE_LOG_PERIOD_MS            50  /* run log: one row every 50 ms plus one per camera sample */


/* ---- After the lap: go to the centre of the gray field, then "sound mode" ----
 * Centre read from the camera with the robot on it: ID 1 at (0.05, -0.58) m, 89 deg. */
#define GRAY_CENTER_X_MM             -5   /* middle of the measured sheet corners (was 50, -580) */
#define GRAY_CENTER_Y_MM           -638
#define GRAY_FIELD_HALF_MM           750   /* 1.5 m x 1.5 m field, assumed aligned with the camera axes */
#define GRAY_EDGE_MARGIN_MM           80   /* robot centre stays this far inside the edge */
#define CENTER_CRUISE_SPEED         1500
#define CENTER_MIN_SPEED             800
#define CENTER_END_SPEED             800
#define CENTER_CAPTURE_MM             50
#define GRAY_SENSOR_FORWARD_MM        50   /* sensor row ahead of the robot centre: fitted 51 mm (46-61) from the
                                              3-pass survey, lanes driven in opposite directions must agree (was 35) */

/* Drive to a point (goto.c) on the pose estimate: the trip to the centre after the lap and the tone
 * targets. No reference path, so no "too far from path" stop. */
#define GOTO_SLOW_MM                 200   /* start slowing down this far from the point        */
#define GOTO_PIVOT_SPEED            1600   /* turn in place: 1300 turned only ~10 deg/s on the gray sheet */
#define GOTO_ALIGN_ENTER_DEG        60.0f  /* turn in place above this heading error            */
#define GOTO_PIVOT_MAX              3000   /* pivot boost ceiling (survey 2: 1600 stalled for seconds) */
#define GOTO_BOOST_STEP              300   /* + PWM each check that turned < 2 deg                */
#define GOTO_BOOST_CHECK_MS          500
#define GOTO_ALIGN_EXIT_DEG         15.0f  /* ...until below this one, then drive an arc        */

/* Tone targets in the gray field (camera mm). 1000 Hz (field 1) -> WHITE target, 1300 Hz (field 2) ->
 * BLACK target. Full-sheet survey of 2026-12-02 (experimentos/gris/mapa_hoja.png): the gradient is radial
 * from the white corner (535, -1105), ~43 us, to the dark corner (-547, -174), ~128 us. The reading stays
 * at ~42 us up to ~700 mm from the white corner and only then rises. Targets 50 mm inside those corners.
 * Keys 1 / 2 re-record them; GRAY_*_REF_US is the mean reading there (0 = not measured). */
#define GRAY_NAV_GOTO                  1   /* 1: tones drive to these points. 0: gradient following (soundnav.c) */
#define GRAY_AUTO_BLIND                2   /* on reaching the gray centre after the lap, switch to camera-less mode by
                                              itself, starting from the pose estimate: 0 off (keys only), 1 encoders +
                                              gyro (like key L), 2 + gray map in the filter (like key O) */
#define GRAY_WHITE_X_MM              490
#define GRAY_WHITE_Y_MM            -1060
#define GRAY_WHITE_REF_US             42
#define GRAY_BLACK_X_MM             -500
#define GRAY_BLACK_Y_MM             -215
#define GRAY_BLACK_REF_US            140
#define GRAY_TARGET_SPEED           1300   /* PWM far from a tone target                         */
#define GRAY_TARGET_CAPTURE_MM        25   /* stop this close to a tone target (camera noise ~10-20 mm) */
#define GRAY_DEAD_RECKON_MS         1500   /* on the encoders alone this long, then wait for the camera */
#define GRAY_MEASURE_SAMPLES          10   /* gray samples averaged at the target (~200 ms)      */

/* Gray-field survey (key M, graymap.h): zigzag over a rectangle, storing pose + five readings every
 * GRAYMAP_SAMPLE_MM driven; key J dumps them, N resumes after a stop. The rectangle is the gray sheet
 * measured with the camera at its four corners, GRAYMAP_MARGIN_MM inside its edges. */
#define GRAYMAP_X0_MM               -545   /* robot centre at the sheet corners, camera, 2026-12-02: */
#define GRAYMAP_X1_MM                536   /* (-547,-174) (-541,-1109) (535,-1105) (536,-167)          */
#define GRAYMAP_Y0_MM              -1107
#define GRAYMAP_Y1_MM               -170
#define GRAYMAP_MARGIN_MM             40   /* the corners were already measured with the robot inside */
#define GRAYMAP_PASSES                 3   /* lanes along X, along Y, along X shifted half a lane: every spot
                                              is crossed 2-3 times (tape marks and noise average out) */
#define GRAYMAP_STALL_MS            3000   /* no progress this long: skip the point (3 skips: stop) */
#define GRAYMAP_LANE_MM               80   /* the sensor row is ~89 mm wide: lanes touch, no gaps */
#define GRAYMAP_SPEED               1400   /* 3 passes: ~6 min instead of ~8 */
#define GRAYMAP_CAPTURE_MM            40
#define GRAYMAP_SAMPLE_MM             25   /* one sample every 25 mm driven: 3 passes ~33 m fit    */
#define GRAYMAP_MAX_SAMPLES         1600   /* 24 B each: 38 KB = 40 m of lanes                      */

/* Which tone means what: field 1 = 1000 Hz, field 2 = 1300 Hz (dsp_config.h). */
#define SOUND_WHITE_FIELD              1
#define SOUND_BLACK_FIELD              2
#define START_TONE_FIELD               1   /* tone that starts the lap, like B, while the robot is idle (1000 Hz) */
#define SOUND_SPEED                 1100
#define SOUND_HEADING_KP             1.2f  /* PWM per 0.1 deg of heading error */
#define SOUND_MAX_TURN               700
#define SOUND_PIVOT_SPEED           1500   /* 1000 was too slow to turn on the gray sheet */
#define SOUND_PIVOT_ENTER_DEG       100.0f
#define SOUND_PIVOT_EXIT_DEG         30.0f
#define SOUND_WEAVE_PWM             150.0f /* sideways weave so the field slope across the path shows */
#define SOUND_WEAVE_PERIOD_MS       3000
#define SOUND_GRAD_MIN              0.002f /* reflectance-index units/mm below which the gradient is noise */
#define SOUND_DIR_SMOOTH             0.35f
/* Sound mode runs on the encoders (odometry) and the five gray sensors only: the camera
 * is used just to re-anchor the pose when it is visible, so the ArUco can be covered. */
#define ODOM_MM_PER_TICK            0.123f /* measured from the lap logs (0.117-0.124)      */
#define ODOM_PIVOT_TRACK_MM          146.0f   /* effective pivot track, 141-151 measured with the camera (re-measured at every calibration turn) */
#define GRAY_BLACK_US                  334   /* reading on the darkest area                                           */
#define GRAY_ARRIVE_FRACTION         0.05f /* stop when within this fraction of the white/black reference           */
#define SOUND_PERIOD_MS              100   /* control period of sound mode                  */
#define SOUND_SPIN_PWM              1500   /* calibration turn in place; 1000 turned only ~15 deg/s */
#define SOUND_SPIN_STEP_DEG            3   /* one reading set every 3 deg of turn           */
#define SOUND_SPIN_TIMEOUT_MS      25000
#define SOUND_SPIN_MIN_SNR           3.0f  /* below this the calibration turn is not trusted */
/* Lateral position of S1..S5 from the centre line, mm, left positive (measured for Entrega 2: the
 * outer sensors are 44.4 mm out, not 2 x the inner 9.5 mm spacing). */
#define GRAY_SENSOR_LAT_MM          { 44.4f, 9.5f, 0.0f, -9.5f, -44.4f }
#define GRAY_SENSOR_OFFSET_US       { 6.0f, 0.0f, -9.0f, -3.0f, 6.0f }   /* each sensor minus the row mean, 3-pass survey */

/* Localization without the camera (localize.h): particle filter on core 1. Test of 2026-12-02 (same route,
 * camera only logged): encoders + gyro, error vs camera median 19 mm (max 53), arrivals 23-40 mm (key L);
 * adding the gray map to the filter made it worse, median 82 mm (max 185), so it is the experimental key O.
 * The gray map is then used to check the reading at the target. */
#define LOC_PERIOD_MS                 50   /* Locate task: odometry every 50 ms, gray update every 100 ms */
#define LOC_PIVOT_TRACK_MM         125.0f  /* turning in place: measured 109-146 (track slip), so the middle */
#define LOC_DS_K                    0.04f  /* distance noise per mm driven                                 */
#define LOC_DS_MIN_MM                0.3f
#define LOC_DRIVE_TH_K              0.08f  /* heading noise while driving, per rad turned                 */
#define LOC_TH_PER_MM            0.00015f  /* ... and per mm driven (0.9 deg per 100 mm)                   */
#define LOC_PIVOT_TH_K              0.15f  /* heading noise turning in place, per rad (track 109-146)      */
#define LOC_MEAS_MIN_US              3.0f  /* reading noise: 3 us + 8 % (5.5 us on the light plateau)      */
#define LOC_MEAS_K                  0.08f
#define LOC_TEMPER                  0.20f  /* the 5 sensors and consecutive readings are correlated (0.35 made
                                              the cloud collapse to 6 mm while it was 200 mm off, test 1) */
#define LOC_GYRO_TH_K               0.01f  /* with the gyro: heading noise per rad turned. Test 1: gyro vs camera
                                              within 6 deg over 660 deg (scale 0.4 %); 0.03 let the gray map
                                              drag the heading 15 deg off */
#define LOC_GYRO_TH_PER_MM        0.00002f /* ... and per mm driven (gyro bias drift)                       */
#define LOC_JITTER_MM                4.0f  /* after resampling: keeps the cloud wide enough to be corrected */
#define LOC_START_SIGMA_MM          15.0f  /* starting cloud: one camera pose (or the known start spot)    */
#define LOC_START_SIGMA_DEG          3.0f
#define LOC_START_X_MM    GRAY_CENTER_X_MM /* start without camera: robot on the gray centre facing +Y      */
#define LOC_START_Y_MM    GRAY_CENTER_Y_MM
#define LOC_START_DEG               90.0f
#define GYRO_STILL_MS                300   /* motors off and no ticks this long: re-estimate the gyro bias */
#define SOUND_FIT_WINDOW               100  /* points in the plane fit: 5 sensors x 20 control steps (~2 s) */
#define SOUND_FIT_RIDGE            3000.0f

typedef struct {
    const char *name;
    int16_t x_mm;
    int16_t y_mm;
} waypoint_t;

/* Replace every coordinate with a camera measurement on the real track.
 * Each waypoint is approached directly from the current camera pose. Segment
 * shape labels are intentionally absent: the controller follows coordinates.
 */
static const waypoint_t route_waypoints[ROUTE_WAYPOINT_COUNT] = {
    { "P1",  -390, 1100 },
    { "P2",  -190, 1130 },
    { "P3",  -250,  420 },
    { "P4",  -80,  250 },
    { "P5",   -90,  990 },
    { "P6",   110, 1130 },
    { "P7",    70,  430 },
    { "P8",   270,  290 },
    { "P9",   200,  980 },
    { "P10",  400, 1140 },
    { "P11",  420,  230 },
    { "P12",  370,   50 },
    { "P13", -220,   80 },
    { "P14", -420,  100 },
};

/* Start and finish are both P14. The final P14 capture is accepted only after
 * all intervening waypoints have been captured in order.
 */
static const uint8_t route_order[ROUTE_ORDER_COUNT] = {
    13, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13
};

/* Type of each segment of route_order (see path.h). Runs lie on the black straight
 * lines (the two waypoints of a run are on the same line); U-turns join the runs
 * P1->P2, P3->P4, P5->P6, P7->P8, P9->P10; P11->P12 and P13->P14 are the corners
 * of the bottom rectangle. */
#define S_RUN 0
#define S_UT  1
#define S_COR 2
static const uint8_t route_segment_type[ROUTE_ORDER_COUNT - 1] = {
    S_RUN,  /* P14->P1  left line, going up       */
    S_UT,   /* P1->P2   U-turn                    */
    S_RUN,  /* P2->P3                             */
    S_UT,   /* P3->P4                             */
    S_RUN,  /* P4->P5                             */
    S_UT,   /* P5->P6                             */
    S_RUN,  /* P6->P7                             */
    S_UT,   /* P7->P8                             */
    S_RUN,  /* P8->P9                             */
    S_UT,   /* P9->P10                            */
    S_RUN,  /* P10->P11 right line, going down    */
    S_COR,  /* P11->P12 corner                    */
    S_RUN,  /* P12->P13 bottom line               */
    S_COR,  /* P13->P14 corner, then P14          */
};

#endif
