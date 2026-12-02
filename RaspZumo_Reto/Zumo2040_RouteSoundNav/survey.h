#ifndef SURVEY_H
#define SURVEY_H
/* Survey mode (key V): the robot is placed by hand on the black line, pointing the way it drives,
 * and button A saves a point: the mean of SURVEY_SAMPLES fresh camera poses (~1 s, robot still).
 * The points are dumped with key S and turned into the lap path on the PC
 * (host_test/survey_to_route.py -> survey_route.h). Measuring the line with the same camera and marker
 * used for control cancels the camera's own errors (perspective of the raised marker, tilt). */
#include <stdbool.h>
#include "robot.h"
void survey_toggle(robot_t *r);
bool survey_active(void);
void survey_button(robot_t *r);    /* button A in survey mode: start averaging a point */
void survey_step(robot_t *r);      /* every control pass */
void survey_undo(void);
void survey_dump(void);
#endif
