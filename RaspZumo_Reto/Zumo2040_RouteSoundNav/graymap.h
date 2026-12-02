#ifndef GRAYMAP_H
#define GRAYMAP_H
/*
 * Gray-field survey (key M): the robot sweeps the gray sheet in several passes of straight lanes
 * (line mode of goto.c) and every GRAYMAP_SAMPLE_MM driven stores the pose (estimate and last camera
 * sample) and the five reflectance readings in RAM. Key J dumps them as CSV; on the PC
 * host_test/gray_map.py turns them into the map of reading vs position (the training data for
 * a gray-level model, REQ-LOC-07/08).
 */
#include <stdbool.h>
#include <stdint.h>

#define GRAYMAP_MAX_WP 128

/* Lanes over the rectangle x0..x1, y0..y1 (robot-centre limits), `lane_mm` apart, in `passes` passes:
 * pass 0 lanes along X, pass 1 along Y, pass 2 along X shifted half a lane, pass 3 along Y shifted, ...
 * so every spot is crossed several times from different directions. Each lane is 2 points (start, end):
 * even indices are lane starts (reached as a point), odd ones lane ends (driven along the line from
 * the start). Returns the number of points written. */
int graymap_plan(float x0, float x1, float y0, float y1, float lane_mm, int passes, float out[][2], int max_pts);

#endif
