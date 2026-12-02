#ifndef FLIGHTLOG_H
#define FLIGHTLOG_H
/*
 * Flight recorder: the whole run (lap, trip to the gray centre, blind mode, tone targets) is kept in RAM so
 * the robot can run without the USB cable; key F dumps it afterwards.
 *  - Events: every log line (lap start, waypoints, BLIND ON, tones, ARRIVED, stops...) with its time, except
 *    the high-rate GOTO / LOC / RX POSE / SOUND / RUNNING lines. Written by the Monitor task (core 1) as it prints them.
 *  - Track: one record every FLIGHT_TRACK_MS from the Control task (core 0): state, the pose used to steer,
 *    the last camera pose and its age, the filter spread and the gray reading.
 * Both are rings (the oldest data is overwritten) and are cleared when a lap or the trip to the centre starts.
 * Analysis on the PC: host_test/analyze_flight.py.
 */
#include <stdbool.h>
#include <stdint.h>

#define FLIGHT_TEXT_BYTES   5120
#define FLIGHT_TRACK_MAX     600   /* 24 B each: 600 x 250 ms = 150 s */
#define FLIGHT_TRACK_MS      250

typedef struct {                   /* 24 B */
    uint32_t t_ms;
    int16_t x, y, th_ddeg;         /* pose used to steer (blind filter or camera + encoder estimate) */
    int16_t cam_x, cam_y, cam_th_ddeg;
    uint16_t cam_age_ms;           /* age of that camera pose now (65535 = none / very old) */
    uint16_t spread_mm;            /* blind filter spread (0 when not blind) */
    uint16_t gray_us;              /* mean of the five sensors */
    uint8_t state;                 /* route_state_t */
    uint8_t flags;                 /* FLIGHT_F_* */
} flight_rec_t;

#define FLIGHT_F_BLIND     0x01
#define FLIGHT_F_GRAYMAP   0x02    /* blind filter uses the gray map */
#define FLIGHT_F_CENTRE    0x04    /* RUNNING: trip to the gray centre (else the lap) */
#define FLIGHT_F_NAV       0x08    /* driving to a tone target */
#define FLIGHT_F_WHITE     0x10    /* ... the white one (else black) */

void flight_init(void);                         /* before the scheduler */
void flight_reset(void);                        /* new run */
void flight_text_add(const char *line);         /* Monitor task: one printed log line */
void flight_track_add(const flight_rec_t *rec); /* Control task; never waits (a busy recorder skips the record) */
void flight_request_dump(void);                 /* key F: the Monitor task prints the recorder */
bool flight_dump_requested(void);               /* Monitor task: take the request */
void flight_dump(void);                         /* Monitor task */

#endif
