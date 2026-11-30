# C. Using the camera pose to follow the route

Source: `Avance2/route_follower.c` (control loop), `Avance2/route_config.h` (waypoints and gains),
`Avance2/lp_can.h` (pose packet). The Pico 2 W receives the camera JSON over WiFi and forwards the pose of
our marker over CAN (ID `0x101`, every 50 ms); the Zumo 2040 runs the route follower.

## 1. Overview

The route is the ordered list `P14 → P1 → P2 → … → P13 → P14`, stored as 14 camera-frame
coordinates (mm) in `route_waypoints[]` plus an index list `route_order[]` (15 entries, because P14 is both
start and finish). The tractor keeps one integer, `target_order_index`, that says which waypoint is the current
target. Every time a new camera measurement arrives it runs the same check (below) and updates the motors.
The camera is the only source used to decide that a waypoint was reached; the wheel encoders are only used to
even out the speed of the two wheels.

```
CAN 0x101 ──► new pose? ──► distance to target ≤ 100 mm? ── yes ─► capture, stop, next target
 (x,y,θ,seq)                         │ no
                                     ▼
                  bearing of leg (source → target) vs. camera heading
                                     │
                     |error| > 5° ?  ├─ yes ─► pivot in place (±1150)
                                     └─ no  ─► drive straight (1300, or 700 within 250 mm)
                                     ▼
                        encoder trim ─► motors_set_speeds(left, right)
```

## 2. The periodic check, step by step

| Requirement | What the code does |
|---|---|
| **Receive a fresh camera measurement (x, y, θ)** | `mcp2515_read_message()` is polled every loop (10 ms, `ROUTE_LOOP_PERIOD_MS`). `lp_unpack()` decodes `x`, `y` (mm) and `angle` (0.1°). A measurement counts as *new* only when the camera sequence byte `seq` changed, so repeated CAN frames carrying the same camera sample do not trigger a control step. The pose is accepted only if `status` has both VALID and FRESH bits, a CAN frame arrived in the last 300 ms, and `seq` advanced in the last 300 ms (`pose_fresh`). |
| **Locate the tractor on the current path section** | The path section is the segment `source → target`, where `source = route_order[target_order_index-1]` and `target = route_order[target_order_index]`. The tractor's position on it is given by the Euclidean distance from the camera `(x, y)` to the target, `distance_to()`. |
| **Identify the target ahead in the stored waypoint order** | `target_order_index` only increases, by one, when a waypoint is captured. Waypoints cannot be skipped or visited out of order, and the final P14 is accepted only after P13 has been captured. |
| **Define the required turn** | The desired heading is the bearing of the current leg, `atan2(target.y − source.y, target.x − source.x)`. The turn needed is `heading_error = wrap(bearing − camera_angle)`, wrapped to ±180°. See section 3. |
| **Define the required forward speed** | `ROUTE_CRUISE_SPEED = 1300` while the target is farther than `ROUTE_NEAR_DISTANCE_MM = 250` mm, `ROUTE_NEAR_SPEED = 700` inside that radius, so the tractor arrives slowly and the 100 mm capture is not overshot. While pivoting the forward speed is 0. |
| **Update the left and right motor commands** | Pivot: `left = ∓1150`, `right = −left`. Straight: `left = right = base`, then each wheel is corrected by the encoder trim (`apply_encoder_trim`) and clamped to ±2000 (`ROUTE_MAX_SPEED`). `motors_set_speeds(left, right)` is called at every new camera sample. |
| **Stop the tractor at the final position** | When the capture of the last entry of `route_order` (P14) happens, `target_order_index` reaches `ROUTE_ORDER_COUNT`, the state becomes `DONE`, `motors_set_speeds(0, 0)` is called and it is called again on every iteration while in `DONE`. Console: `One ordered lap complete at P14. Motors stopped.` |

### Waypoint-reached test

```c
if (distance <= ROUTE_CAPTURE_RADIUS_MM) {      // 100 mm
    ++target_order_index;                       // next waypoint in stored order
    heading_alignment_needed = true;            // force a re-aim before moving again
    motors_set_speeds(0, 0);                    // stop on the waypoint
}
```

Stopping on every waypoint is what makes the corner turn clean: the tractor is stationary and (within 10 cm)
on the waypoint when it starts rotating.

### Safety behavior

- Start is refused unless the camera data is fresh, the encoders are initialized, and the tractor is within
  120 mm of P14 (`ROUTE_START_RADIUS_MM`).
- If the camera or CAN data goes stale, the state changes to `PAUSED_DATA_LOSS`, the motors are stopped, and
  the run continues toward the *same* target when fresh data returns.

## 3. The turns (the "90-degree turn" requirement)

The turn is **not hard-coded**. At every capture the code recomputes the bearing of the next leg from the
stored waypoint coordinates and rotates until the camera heading matches it:

1. After the capture the tractor is stopped on the corner and `heading_alignment_needed = true`.
2. `heading_error = wrap_ddeg(bearing − pose.angle_ddeg)`, a signed value in tenths of degree, from the camera.
3. If `|error| > 50` (5°) the tractor **pivots in place**: `heading_error > 0` → `left = −1150, right = +1150`
   (counter-clockwise); otherwise the opposite. Both wheels turn at equal and opposite speed, so the
   rotation center is the middle of the axle. The position is therefore not displaced while it turns, and the
   tractor stays over the track at the corner instead of cutting it with an arc.
4. Each new camera sample re-evaluates the error. The pivot ends when `|error| ≤ 40` (4°). The 5°/4° pair
   is a hysteresis band (`ROUTE_HEADING_ALIGN_ENTER/EXIT_DDEG`) so the tractor does not hunt around the
   target heading.
5. Then it drives straight on the new leg.

Because the stopping criterion is the *measured* heading and not a timer or a fixed encoder count, battery
level and floor friction do not change the angle obtained.

Turns required by the surveyed route (computed from `route_waypoints[]`):

| Leg | Bearing | Turn at the start of the leg | Leg length |
|---|---|---|---|
| P14 → P1 | 88.3° | (initial alignment) | 1000 mm |
| P1 → P2 | 8.5° | −79.8° | 202 mm |
| P2 → P3 | −94.8° | −103.4° | 713 mm |
| P3 → P4 | −45.0° | +49.8° | 240 mm |
| P4 → P5 | 90.8° | +135.8° | 740 mm |
| P5 → P6 | 35.0° | −55.8° | 244 mm |
| P6 → P7 | −93.3° | −128.3° | 701 mm |
| P7 → P8 | −35.0° | +58.3° | 244 mm |
| P8 → P9 | 95.8° | +130.8° | 694 mm |
| P9 → P10 | 38.7° | −57.1° | 256 mm |
| P10 → P11 | −88.7° | −127.4° | 910 mm |
| P11 → P12 | −105.5° | −16.8° | 187 mm |
| P12 → P13 | 177.1° | −77.4° | 591 mm |
| P13 → P14 | 174.3° | −2.8° | 201 mm |

(Positive = counter-clockwise. Angle convention assumed by the code: 0° = +X axis, positive CCW.)

Since the waypoints are measured on the real track, the turns are the real ones and not all are exactly 90°
(the first corner is ≈ 80°, the sharpest ≈ 136°). The general 90° case is handled by the same routine.

## 4. Wheel speed feedback (encoders)

While driving straight, the Zumo's quadrature encoders are read on every loop and accumulated per camera sample.
`update_encoder_trim()` compares the expected ticks for the commanded PWM against the measured ticks
for each wheel and applies a PI correction (`ROUTE_ENCODER_KP = 1.5`, `KI = 0.10`, limited to ±500) to that
wheel's command. This compensates the left/right motor mismatch so the tractor drives straight between
turns. The trim is reset at each pivot and at each capture so static friction during rotation is not affected.

## 5. Parameters

| Parameter | Value | Meaning |
|---|---|---|
| `ROUTE_CAPTURE_RADIUS_MM` | 100 | waypoint considered reached |
| `ROUTE_START_RADIUS_MM` | 120 | max distance to P14 to accept the start |
| `ROUTE_CRUISE_SPEED` / `ROUTE_NEAR_SPEED` | 1300 / 700 | speed far / within 250 mm of target |
| `ROUTE_PIVOT_SPEED` | 1150 | wheel speed (±) while rotating in place |
| `ROUTE_HEADING_ALIGN_ENTER/EXIT_DDEG` | 50 / 40 | start / stop pivot (5° / 4°) |
| `ROUTE_CAN_TIMEOUT_MS`, `ROUTE_SEQUENCE_TIMEOUT_MS` | 300 | stale-data limits |
| `ROUTE_LOOP_PERIOD_MS` | 10 | main loop period (decisions happen on each new camera sample) |

## 6. Limitations (to state honestly in the report)

- The check runs on every *new camera sample* (the camera sets the rate, the main loop polls every 10 ms),
  not on a fixed-period timer.
- On a straight leg the tractor holds the bearing of the leg but does not compute or correct a lateral
  (cross-track) offset; a drift is corrected only through the heading when it exceeds 5°, plus the encoder
  trim. `ROUTE_HEADING_KP` and `ROUTE_MAX_TURN_CORRECTION` are defined, but in the current code the
  proportional heading term is set to 0 in the straight branch (it drives straight inside the deadband and
  pivots outside it).
- Capture is by a 100 mm radius around the camera-measured marker position, so the tractor may start a turn up
  to ~10 cm before/after the exact corner. The marker is assumed to be at the robot center
  (`ROUTE_MARKER_AT_ROBOT_CENTER` is 0 in the config; a marker offset is not compensated).
- The heading convention (0° = +X, CCW positive) must match the camera's; if it does not, the pivot direction
  is inverted and the angle must be converted before computing `heading_error`.
- The accuracy of the turns depends on the camera's angle noise and latency; the 4°–5° band was chosen to be
  larger than that noise.
