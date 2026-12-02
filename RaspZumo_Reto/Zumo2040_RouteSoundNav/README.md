# Zumo 2040 route follower + sound mode (core 0 control, core 1 sensors)

Firmware of the Pico on the Zumo 2040. It receives the camera pose (CAN `0x101`) and the tone command
(CAN `0x102`) from the Pico 2 W (`../Pico2w_PositioningAudio_CAN`), drives one lap P14 -> P1 -> ... -> P14, goes to
the centre of the gray field and then moves toward the white or black side according to the tone.

## Source map
| File | Role |
|---|---|
| `route_follower.c` | `main()`: init, core 1 launch, 10 ms loop (encoders, CAN, console, state machine) |
| `robot.h` | `robot_t`: the whole state in one struct; shared helpers |
| `lap.c` | start checks, pure-pursuit step, pose-loss pause (R8), path to the gray centre |
| `sound_mode.c` | 360 deg calibration turn, gradient steering by tone, camera pose correction |
| `drive.c` | closed-loop wheel speed: PI trim from the encoders, the only place that sets motor PWM |
| `sampler.c` | **core 1**: reads the 5 reflectance sensors and publishes the latest sample |
| `console.c` | USB keys and the 1 s status line |
| `path.c` | straight runs + semicircular U-turns + corner arcs, speed profile |
| `odometry.c`, `gradient.c`, `spinscan.c`, `soundnav.c`, `graylevel.c`, `encoders.c`, `mcp2515.c` | algorithms and drivers |
| `route_config.h` | waypoints, gains, gray-field geometry |

## Cores
- **Core 0**: everything that has deadlines: encoders (PIO), CAN (SPI0), control loop every 10 ms, motors, console.
- **Core 1**: `sampler.c`. A reflectance read busy-waits up to 5 ms with interrupts off; on core 0 that stalled
  the control loop, now it only stalls core 1. Core 1 publishes `gray_sample_t` (sequence, time stamp, 5 times) inside a
  `critical_section`; core 0 copies the newest one when it needs it and never waits for a sensor.
- The status line prints the longest core-0 loop pass and the core-1 read count / duration (evidence for the multicore test).

## Build
`cmake -G Ninja -S . -B build && ninja -C build` (Pico SDK 2.3.1; the Pololu library is in `zumo-2040-robot/`).
Disconnect the MCP2515 INT wire from GP12 (the encoder uses it; CAN is polled).

## Procedure
1. Open the USB serial terminal; it prints the CAN frames while parked. `H` lists the keys.
2. Put the robot on P14 facing P1 and press `B` (or button A; not button B: it is the flash chip-select and reading it crashed core 1). Start is refused unless the pose is fresh, the encoders
   work and the robot is within `ROUTE_START_RADIUS_MM` of P14.
3. The lap ends at the last path point; the robot then drives to `GRAY_CENTER_*`, turns 360 deg in place to calibrate the
   sensors (`spinscan.c`) and waits for a tone: field 1 (1000 Hz) -> white, field 2 (1300 Hz) -> black.
4. If the pose is lost for more than 300 ms the motors stop and the lap resumes when it returns.

Keys: `B` lap, `G` go to the gray centre now, `W`/`K` simulate a white/black tone, `+`/`-` lap speed (before `B`),
`R` read the gray sensors, `Z` repeat the calibration turn, `X` stop, `D` dump the lap log (CSV), `C` send a CAN test frame, `H` help.

## Path
The lap visits the 14 waypoints P14 -> P1 -> ... -> P14. Between them the path follows the shape of the track line
(`survey_route.h`, a point every 15 mm, measured with the positioning camera); `path.c` computes curvature and a speed
profile (v ~ sqrt(R) below `ROUTE_SLOW_RADIUS_MM`, braking/acceleration limits per mm). Every 10 ms the pose estimate
(`pose_est.c`: encoders plus camera samples corrected for their age) selects the closest path point, a pure-pursuit
point gives the curvature, and the wheels get `v (1 -/+ k track/2)`. Details: `../FUNCIONAMIENTO.md`.

## Tuning with the run log
During the lap one sample per camera pose is stored in RAM (`runlog.h`). After the lap press `D`, save the output and run
`python3 host_test/analyze_log.py capture.txt analysis.png` (logs of the track tests: `../experimentos/`) (cross-track error, pose period, ticks per PWM, mm per tick).
Raise the lap speed with `+` one step at a time and stop when the cross-track error grows quickly.

## CAN wiring
MCP2515 on SPI0 (MISO 0, CS 1, SCK 2, MOSI 3), 500 kbps, 8 MHz crystal. The Pico 2 W uses GPIO4/5/6/7. If the Zumo prints
`CANSTAT after reset=0x80` its SPI is fine; if it receives nothing check CANH/CANL, ground and termination.
Protocol: `../common/can_protocol/` (`lp_can.h` 0x101 pose, `audio_can.h` 0x102 tone).
