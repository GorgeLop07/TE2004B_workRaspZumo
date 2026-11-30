#!/usr/bin/env python3
"""Host test: simulates the pure-pursuit controller of route_follower.c (real path.c)
on a differential-drive model. Usage: sim_path.py out.png [run_log.csv]
The optional CSV has the same format the Zumo dumps, to test analyze_log.py."""
import math, sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import ctypes
from pathtool import *

# --- simulation: differential drive, pose at 20 Hz with latency, speed ~ k*PWM
KV = 0.0755         # mm/s per PWM unit, measured from the first lap log (0.0645 ticks/PWM/100ms * 10 * 0.117 mm/tick)
W = C("ROUTE_TRACK_WIDTH_MM"); LAT = 0.15; DT = 0.001; CAM = 0.16  # measured: camera ~10 Hz, frame_age 90-150 ms
x, y = wps[order[0]][1:]; th = math.atan2(wps[order[1]][2]-y, wps[order[1]][1]-x)
cmd = (0.0, 0.0); idx = 0; pivot = False; hist = []; pose_buf = []; t = 0; nextcam = 0; xs = []
stop = False
rows = []; KT = 8.5  # encoder ticks per mm, measured (0.117 mm/tick)
last_enc = [0.0, 0.0]; odo = [0.0, 0.0]
out_csv = sys.argv[2] if len(sys.argv) > 2 else None
while t < 120 and not stop:
    if t >= nextcam:
        nextcam += CAM
        pose_buf.append((t + LAT, x, y, th))
    while pose_buf and pose_buf[0][0] <= t:
        _, px, py, pth = pose_buf.pop(0)
        px += np.random.normal(0, 2); py += np.random.normal(0, 2); pth += np.random.normal(0, 0.01)
        idx = lib.path_closest(ctypes.byref(path), ctypes.c_float(px), ctypes.c_float(py), idx, int(C("ROUTE_SEARCH_WINDOW_PTS")))
        if idx >= path.count - 1: stop = True; break
        v = P[idx, 4]
        ratio = min(1, max(0, (v - C("ROUTE_MIN_SPEED") * K) / ((C("ROUTE_CRUISE_SPEED") - C("ROUTE_MIN_SPEED")) * K)))
        ld = K * (C("ROUTE_LOOKAHEAD_MIN_MM") + ratio * (C("ROUTE_LOOKAHEAD_MAX_MM") - C("ROUTE_LOOKAHEAD_MIN_MM")))
        li = lib.path_lookahead_index(ctypes.byref(path), idx, ctypes.c_float(ld))
        dx, dy = P[li, 0] - px, P[li, 1] - py; d = math.hypot(dx, dy)
        a = (math.atan2(dy, dx) - pth + math.pi) % (2 * math.pi) - math.pi
        if abs(a) > math.radians(C("ROUTE_PIVOT_ENTER_DDEG")/10): pivot = True
        elif abs(a) <= math.radians(C("ROUTE_PIVOT_EXIT_DDEG")/10): pivot = False
        if pivot:
            s = C("ROUTE_PIVOT_SPEED"); cmd = (-s, s) if a > 0 else (s, -s)
        else:
            k = 2 * math.sin(a) / d if d > 1 else 0
            cmd = (v * (1 - k * W / 2), v * (1 + k * W / 2))
        el, er = odo[0] - last_enc[0], odo[1] - last_enc[1]; last_enc = list(odo)
        rows.append((int(t * 1000), int(px), int(py), int(math.degrees(pth) * 10), len(rows) % 256, int(pivot), idx,
                     np.hypot(px - P[idx, 0], py - P[idx, 1]), int(math.degrees(a) * 10), 0 if pivot else k, int(v),
                     int(cmd[0]), int(cmd[1]), int(el), int(er), 0, 0))
    vl, vr = cmd[0] * KV, cmd[1] * KV
    x += (vl + vr) / 2 * math.cos(th) * DT; y += (vl + vr) / 2 * math.sin(th) * DT
    odo[0] += vl * DT * KT; odo[1] += vr * DT * KT
    th += (vr - vl) / W * DT; t += DT
    xs.append((x, y, (vl + vr) / 2))
R = np.array(xs)
wpd = {n: min(np.hypot(R[:,0]-px, R[:,1]-py)) for n, px, py in wps}
print("closest approach to each waypoint (mm):", {k: round(v) for k, v in wpd.items()})
dev = [np.min(np.hypot(P[:,0]-a, P[:,1]-b)) for a, b in R[::50, :2]]
print(f"lap time {t:.1f} s (sim speed scale assumed), max cross-track {max(dev):.1f} mm, mean {np.mean(dev):.1f} mm")

fig, ax = plt.subplots(1, 2, figsize=(13, 6))
sc = ax[0].scatter(P[:,0], P[:,1], c=P[:,4], s=6, cmap="viridis"); plt.colorbar(sc, ax=ax[0], label="speed command (PWM)")
ax[0].plot(R[::20,0], R[::20,1], "r", lw=1, label="simulated robot")
for n, px, py in wps: ax[0].plot(px, py, "ko"); ax[0].annotate(n, (px, py), textcoords="offset points", xytext=(4, 4))
ax[0].set_aspect("equal"); ax[0].legend(); ax[0].set_title("Bezier path through waypoints and simulated run")
ax[1].plot(P[:,2], 1/np.maximum(np.abs(P[:,3]), 1e-6)); ax[1].set_ylim(0, 1500)
ax[1].set_xlabel("arclength (mm)"); ax[1].set_ylabel("turn radius (mm)"); ax[1].set_title("Path radius of curvature")
if out_csv:
    with open(out_csv, "w") as f:
        f.write("#LOG_BEGIN samples=%d dropped=0\n#META simulated\n" % len(rows))
        f.write("L,t_ms,x_mm,y_mm,angle_ddeg,seq,pivot,path_idx,xte_mm,alpha_ddeg,curvature,speed,cmd_l,cmd_r,enc_l,enc_r,trim_l,trim_r\n")
        for r in rows: f.write("L," + ",".join(("%.6f" % c if isinstance(c, float) else str(c)) for c in r) + "\n")
        f.write("#LOG_END\n")
plt.tight_layout(); plt.savefig(sys.argv[1] if len(sys.argv) > 1 else "sim_path.png", dpi=110)
