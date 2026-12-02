#!/usr/bin/env python3
"""Flight recorder dump (key F on the Zumo) -> events, blind-mode error and a plot.

Usage: analyze_flight.py capture.txt [out.png]
The capture holds "#FLIGHT_BEGIN ... #FLIGHT_END" (the last block in the file is used; serial-logger time
stamps at the start of each line are ignored). Event lines are "E,<t_ms> <text>", track lines
"F,t_ms,state,flags,x,y,th_ddeg,cam_x,cam_y,cam_th_ddeg,cam_age_ms,spread_mm,gray_us" (one every 250 ms).

Blind-mode error: the camera pose is <cam_age_ms> old, so it is compared with the pose the robot used at the
instant the camera saw it (track interpolated in time), not with the current one."""
import re, sys
import numpy as np

STATES = ["CAN_MONITOR", "RUNNING", "PAUSED", "SOUND", "MAPPING", "DONE"]
F_BLIND, F_GRAYMAP, F_CENTRE, F_NAV, F_WHITE = 1, 2, 4, 8, 16

def read_block(path):
    blocks, cur = [], None
    for line in open(path, errors="replace"):
        line = re.sub(r"^\s*[0-9.]+ ", "", line.rstrip("\n"))
        if line.startswith("#FLIGHT_BEGIN"): cur = {"head": line, "E": [], "F": []}
        elif line.startswith("#FLIGHT_END") and cur is not None: blocks.append(cur); cur = None
        elif cur is not None and line.startswith("E,"):
            t, _, text = line[2:].partition(" ")
            cur["E"].append((int(t), text))
        elif cur is not None and line.startswith("F,") and not line.startswith("F,t_ms"):
            cur["F"].append([int(v) for v in line[2:].split(",")])
    if not blocks: sys.exit("no complete #FLIGHT_BEGIN ... #FLIGHT_END block in " + path)
    return blocks[-1]

def main():
    b = read_block(sys.argv[1]); out_png = sys.argv[2] if len(sys.argv) > 2 else "flight.png"
    print(b["head"])
    F = np.array(b["F"], dtype=float) if b["F"] else np.zeros((0, 13))
    t0 = min([e[0] for e in b["E"]] + ([F[0, 0]] if len(F) else []))
    print("\nEvents (s from the first record):")
    for t, text in b["E"]:
        print(f"  {(t - t0) / 1000:7.2f}  {text}")
    if not len(F): return
    t, st, fl, x, y, th, cx, cy, cth, age, spread, gray = F.T
    blind = (fl.astype(int) & F_BLIND) > 0
    for name, m in (("lap", (st == 1) & ((fl.astype(int) & F_CENTRE) == 0)),
                    ("trip to the centre", (fl.astype(int) & F_CENTRE) > 0),
                    ("sound mode", st == 3)):
        if m.any(): print(f"\n{name}: {(t[m][-1] - t[m][0]) / 1000:.1f} s of records")
    if blind.any():
        # camera seen at t - age; compare with the pose used at that instant (interpolated)
        ok = blind & (age < 600)
        tc = t[ok] - age[ok]
        ex = np.interp(tc, t, x) - cx[ok]; ey = np.interp(tc, t, y) - cy[ok]
        err = np.hypot(ex, ey)
        dth = (np.interp(tc, t, np.unwrap(np.radians(th / 10))) - np.radians(cth[ok] / 10) + np.pi) % (2 * np.pi) - np.pi
        mode = "encoders + gyro + gray map" if ((fl.astype(int) & F_GRAYMAP) > 0)[blind].any() else "encoders + gyro"
        print(f"\nBLIND ({mode}): {blind.sum()} records, {ok.sum()} with a camera pose < 600 ms old")
        if ok.any():
            print(f"  position error vs camera: median {np.median(err):.0f} mm, p95 {np.percentile(err, 95):.0f} mm, max {err.max():.0f} mm")
            print(f"  heading error: median {np.degrees(np.median(np.abs(dth))):.1f} deg, max {np.degrees(np.abs(dth).max()):.1f} deg")
            print(f"  filter spread: median {np.median(spread[blind]):.0f} mm")
    arrived = [e for e in b["E"] if e[1].startswith("ARRIVED")]
    if arrived:
        print("\nArrivals:")
        for tt, text in arrived: print(f"  {(tt - t0) / 1000:7.2f}  {text}")
    try:
        import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
        fig, ax = plt.subplots(figsize=(8, 9))
        cam_ok = age < 600
        ax.plot(cx[cam_ok], cy[cam_ok], ".", ms=3, color="0.6", label="camera")
        ax.plot(x[~blind], y[~blind], "-", lw=1, color="tab:blue", label="pose used (camera + encoders)")
        if blind.any(): ax.plot(x[blind], y[blind], "-", lw=1.5, color="tab:red", label="pose used (blind)")
        ax.set_aspect("equal"); ax.legend(loc="best"); ax.set_xlabel("x (mm)"); ax.set_ylabel("y (mm)")
        plt.tight_layout(); plt.savefig(out_png, dpi=110); print("\nsaved", out_png)
    except Exception as e:
        print("plot skipped:", e)

if __name__ == "__main__":
    main()
