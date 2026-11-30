# Zumo 2040 route follower

Pico C firmware for one camera-guided lap of the ordered route
`P14 -> P1 -> P2 -> ... -> P13 -> P14`. Camera pose is received over CAN
(`0x101`, 8-byte `lp_can.h` packet); line sensors center the robot on straight
sections and guide it around the seven physical curves.

## Hardware and build

- Target board: Raspberry Pi Pico on the Zumo 2040.
- CAN: MCP2515 over SPI0 using the same pin mapping and driver as the existing
  `ZumoLocalPositioningCAN` example (MISO 0, CS 1, SCK 2, MOSI 3). INT uses Pico
  physical header pin 16 (GPIO12).
- Install/initialize the official Pololu `zumo-2040-robot` repository at
  `zumo-2040-robot/`, including its `c/pololu_zumo_2040_robot` library. Or pass
  `-DZUMO_ROBOT_LIBRARY_DIR=/absolute/path/to/c/pololu_zumo_2040_robot` to CMake.
- Configure with the Raspberry Pi Pico SDK, then build the
  `ZumoRouteFollower` target. CMake checks that the Pololu library is available
  before configuring.

The MCP2515 driver and `lp_can.h` were copied from the existing Zumo CAN
receiver example. CAN data is big-endian signed x/y millimeters and angle in
tenths of degrees, followed by validity/freshness bits and a camera sequence
byte. Both CAN arrival timeout and camera sequence progress timeout are checked;
repeated CAN frames do not count as new camera measurements.

## Required track survey before motion

The route is deliberately disabled by default. In `route_config.h`:

1. Survey and enter all P1-P14 x/y coordinates in the camera's coordinate
   frame. The start heading is derived from P14 to P1; live camera heading is
   used on straight sections, while line sensors steer through curves.
2. Record the coordinate origin, axis directions, angle zero and sign, and
   marker-to-robot-center offset in `ROUTE_COORDINATE_NOTES`. The code currently
   assumes angle zero is +X and positive is counterclockwise; update
   `pose_to_math_angle()` if the surveyed camera convention differs.
3. Confirm the marker pose represents robot center, or account for its offset.
4. Confirm line polarity. The current setting assumes the calibrated readings
   are larger over the dark line.
5. Only then set `ROUTE_CALIBRATED` to `1`.

Zeroed waypoint coordinates are placeholders, not estimates from the route
drawing. A start is refused unless the route is enabled, line sensors have been
calibrated, the pose and sequence are fresh, and the robot is near P14 facing
toward P1.

## On-robot procedure

1. Power on the Zumo and open its USB serial terminal. It starts printing live
   CAN frames and decoded pose values immediately. Type `c` for a CAN test TX.
2. Type `a` to begin line calibration. Move the robot so each sensor sees both the line and the
   surrounding surface, then type `a` again to finish.
   Physical button A works too.
3. Place the robot at P14 facing P1. Type `b` to request start; physical button B works too.
   Pose data must be fresh.
4. The robot stops after the ordered final P14 capture. A pose timeout stops
   both motors and resumes the current waypoint only when fresh sequence data
   returns. On straight sections, line loss allows up to 350 ms of camera and
   encoder guided recovery; curves and longer losses stop the robot.

While the terminal monitor is active, press `c` in the terminal to send one diagnostic CAN frame (button C is not used: GPIO0 is the MCP2515 MISO line).
The Zumo prints every received frame as `RX`, decoded pose frames as `RX POSE`,
and its diagnostic frame as `TX` over USB serial.
The diagnostic uses standard CAN ID `0x7F0` with payload `5A 55 <sequence> A5` (`0x102` is now the audio command);
the route pose remains on ID `0x101`. A failed `TX` reports that the MCP2515
could not complete transmission, commonly because no other CAN node ACKed it.
The Pico 2 W sender already logs its pose frames as `TX` over its own USB serial.

The route firmware reads the Zumo's built-in quadrature encoders on GP12/13
(left) and GP8/9 (right). Disconnect the MCP2515 INT wire from GP12: the CAN
driver polls over SPI and does not need INT. During a run, `enc=...` reports
encoder count changes and `trim=...` reports the wheel speed feedback applied
to each motor. The initial encoder scale and gains in `route_config.h` may need
tuning for the motor and battery setup.

For troubleshooting, the Zumo startup log must show `CANSTAT after reset=0x80`.
The Pico 2 W sender (`Pico2wLocalPositioningCAN`) uses SPI0 MISO/CS/SCK/MOSI GPIO4/5/6/7 and INT GPIO20; this Zumo
firmware uses GPIO0/1/2/3 and polls CAN without INT. If the sender prints valid
`TX ID=0x101` data but the Zumo does not print matching `RX ID=0x101` data,
check the CAN transceiver wiring, CANH/CANL, shared ground, termination, and
500 kbps bitrate. If Zumo CANSTAT is not `0x80`, troubleshoot its SPI wiring,
CS, power, and pin mapping first.

The controller limits motor commands to the configured supported range.
Serial diagnostics include state, target waypoint, sequence, progress,
cross-track error, line error, encoder deltas, encoder trim, and motor commands.

## Smooth path following (Bezier + pure pursuit)

The robot no longer stops and pivots at each waypoint. At start-up `path.c`
joins the waypoints (in `route_order`) with cubic Beziers whose tangent at each
waypoint is the direction between its neighbours, so the heading is continuous.
The curve is sampled every ~15 mm with its curvature and a speed profile
(slower in tight curves, braking before them). In the loop, the camera pose
(x, y, heading) selects the closest path point, a pure-pursuit lookahead point
gives a curvature k, and the wheels get `v*(1 -/+ k*track/2)`. No line sensors
are used. Encoder trim is kept. The lap ends at the last path point; if the
robot is more than `ROUTE_LOST_DISTANCE_MM` from the path it stops.

Tuning is in `route_config.h` (`ROUTE_PATH_TANGENT_SCALE`, `ROUTE_LOOKAHEAD_*`,
`ROUTE_*_SPEED`, `ROUTE_SLOW_RADIUS_MM`). To preview the path and a simulated run
on the PC: `python3 host_test/sim_path.py out.png` (builds the real `path.c`).

## Run log for tuning

While the robot follows the path, one sample per camera pose is stored in RAM
(`runlog.h`, up to 2400 samples = 2 min): pose, path progress, cross-track error,
lookahead angle, curvature, commanded speed, motor PWM, encoder ticks and trim.
Nothing is printed during the run. When it is finished (or stopped), connect the
USB serial terminal and press `d` to dump it as CSV (rows start with `L,`).
Save the terminal output to a file and run:

    python3 host_test/analyze_log.py capture.txt analysis.png

It reports pose period and lost camera samples, cross-track error (mean/rms/max
and where along the path), measured encoder ticks per PWM for each wheel,
left/right motor ratio, and mm per encoder tick, and plots the trajectory,
cross-track along the path, commands vs. wheel response and the controller
variables. `host_test/sim_path.py out.png log.csv` writes a simulated log in the
same format to test the script.

## After the lap: gray field centre and sound mode (no camera needed)

1. When the lap ends at P14 the robot builds a path from its pose to the centre of the
   gray field (`GRAY_CENTER_X/Y_MM`, read from the camera with the robot on it:
   ID 1 at (0.05, -0.58) m) and follows it with the same pure-pursuit controller
   (a pivot first if the centre is behind it). Key `g` does this without running the lap.
2. At the centre it enters `SOUND` and first makes a **calibration turn**: 360 deg in
   place reading the five sensors (`spinscan.c`). Each sensor reads slightly differently on
   the same surface; over a full turn the mean of each sensor is its offset, and the
   sinusoid left in the heading gives the direction in which the field gets darker. With
   the camera still visible the turn also measures how much the robot really rotated, so the
   odometry heading is corrected (`effective track` is printed). Key `z` repeats it.
3. From then on **the camera is not needed**: the pose comes from the wheel encoders
   (`odometry.c`, `ODOM_MM_PER_TICK`), the five offset-corrected readings feed a plane fit
   (`gradient.c`) and `soundnav.c` steers. If the camera is visible it only nudges the pose
   gently; if it is covered the robot keeps going (the status line shows `cam=covered`).
4. Tones: the Pico 2 W (`Pico2wLocalPositioningCAN`, now with the tone detector) sends
   `AUDIO_CMD` on CAN `0x102`: field 1 (1000 Hz) = go to **white**, field 2 (1300 Hz) = go to
   **black** (`SOUND_WHITE_FIELD` / `SOUND_BLACK_FIELD`). The last tone stays latched.
   Keys `w` / `k` simulate them. The field edge is a soft limit (using the odometry
   position): the robot slides along it and turns back when the tone changes.
5. Keys: `x` stops, `b` starts a new lap, `r` prints the five sensors, `z` calibration turn,
   `1` / `2` store the current offset-corrected reading as the **white** / **black** reference
   (copy the printed value to `GRAY_WHITE_US` / `GRAY_BLACK_US` to keep it). With a reference set, the
   robot stops (`ARRIVED`) when it is within `GRAY_ARRIVE_FRACTION` of it, and moves again if the
   other tone arrives.
   Why a reflectance index: the sensor reading is a discharge TIME (white ~50 us, dark much longer),
   nearly flat near white, so the plane fit uses `-1000/t` (reflectance) instead of raw microseconds.
   Why two tracks: turning in place the wheels slip (first test: encoders 362 deg, camera 251 deg), so
   `ODOM_PIVOT_TRACK_MM` (141) is used for pivots and `ROUTE_TRACK_WIDTH_MM` for driving. The
   calibration turn ends on the real rotation seen by the camera and re-measures the pivot track.
6. PC test (real C code, simulated radial field with wrong track width, encoder scale error,
   per-sensor offsets and noise): `python3 host_test/sim_sound.py out.png both [seed]`.

Measure on the real setup: `GRAY_SENSOR_FORWARD_MM` (sensor row ahead of the marker),
`GRAY_SENSOR_SPACING_MM`, the field corners in camera coordinates (the code assumes a
1.5 m square aligned with the camera axes, centred on `GRAY_CENTER_*`), and the reading range
with key `r` (larger = darker).

## Pushing the lap speed (finding the limit)

The lap cruise speed can be changed without reflashing: with the robot parked (before `b`) press
`+` / `-` (steps of 250 PWM, from 1000 up to `ROUTE_LAP_CRUISE_LIMIT`). Minimum curve speed, braking,
acceleration and the pure-pursuit lookahead scale with it. The starting value is `ROUTE_CRUISE_SPEED`
(2500). Suggested steps: 2500 -> 3000 -> 3500 -> 4000 ..., one lap each, `d` after every lap and
`python3 host_test/analyze_log.py capture.txt out.png`. Stop raising it when the cross-track error
grows quickly, the robot leaves the path (`too far from path`), or it slips. PC prediction (kinematic
model, camera 6 Hz + 150 ms): `CRUISE=4000 python3 host_test/sim_path.py out.png`.
