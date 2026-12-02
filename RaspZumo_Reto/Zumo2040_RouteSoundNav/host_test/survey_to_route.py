#!/usr/bin/env python3
"""Surveyed points -> lap path (survey_route.h).

Usage: survey_to_route.py capture.txt [out.png]
capture.txt holds the Zumo's survey dump (key S): lines "S,i,x,y,heading" between #SURVEY_BEGIN and
#SURVEY_END (the last dump in the file is used). The points were taken in driving order, from P14 around
the lap back to P14.

A centripetal Catmull-Rom spline passes exactly through every surveyed point (no overshoot on the
uneven spacing of straights and curves); it is resampled every ROUTE_PATH_SPACING_MM and written to
../survey_route.h. The firmware computes curvature and speed from these points (path_build_dense).
The plot compares the surveyed line with the geometric path built from the 14 waypoints."""
import os, re, sys
import numpy as np

here = os.path.dirname(os.path.abspath(__file__)); root = os.path.dirname(here)
cfg = open(os.path.join(root, "route_config.h")).read()
SPACING = float(re.search(r"#define ROUTE_PATH_SPACING_MM\s+([0-9.]+)", cfg).group(1))
MAX_POINTS = int(re.search(r"#define PATH_MAX_POINTS\s+(\d+)", open(os.path.join(root, "path.h")).read()).group(1))

def read_survey(path):
    blocks, cur = [], None
    for line in open(path, errors="replace"):
        line = re.sub(r"^\s*[0-9.]+ ", "", line.strip())          # tolerate logger timestamps
        if line.startswith("#SURVEY_BEGIN"): cur = []
        elif line.startswith("#SURVEY_END") and cur is not None: blocks.append(cur); cur = None
        elif cur is not None and line.startswith("S,"):
            _, i, x, y, h = line.split(",")[:5]; cur.append((float(x), float(y), float(h)))
    if not blocks: sys.exit("no complete #SURVEY_BEGIN ... #SURVEY_END block in " + path)
    return np.array(blocks[-1])

def catmull_rom(pts, samples=40, alpha=0.5):
    """Centripetal Catmull-Rom through all pts (open curve; ends padded by reflection)."""
    P = np.vstack([2 * pts[0] - pts[1], pts, 2 * pts[-1] - pts[-2]])
    out = []
    for i in range(1, len(P) - 2):
        p0, p1, p2, p3 = P[i - 1], P[i], P[i + 1], P[i + 2]
        t0 = 0.0
        t1 = t0 + np.linalg.norm(p1 - p0) ** alpha
        t2 = t1 + np.linalg.norm(p2 - p1) ** alpha
        t3 = t2 + np.linalg.norm(p3 - p2) ** alpha
        for t in np.linspace(t1, t2, samples, endpoint=False):
            a1 = (t1 - t) / (t1 - t0) * p0 + (t - t0) / (t1 - t0) * p1
            a2 = (t2 - t) / (t2 - t1) * p1 + (t - t1) / (t2 - t1) * p2
            a3 = (t3 - t) / (t3 - t2) * p2 + (t - t2) / (t3 - t2) * p3
            b1 = (t2 - t) / (t2 - t0) * a1 + (t - t0) / (t2 - t0) * a2
            b2 = (t3 - t) / (t3 - t1) * a2 + (t - t1) / (t3 - t1) * a3
            out.append((t2 - t) / (t2 - t1) * b1 + (t - t1) / (t2 - t1) * b2)
    out.append(P[-2])
    return np.array(out)

def resample(curve, step):
    d = np.r_[0, np.cumsum(np.hypot(*np.diff(curve, axis=0).T))]
    s = np.arange(0, d[-1], step)
    if d[-1] - s[-1] > step * 0.3: s = np.r_[s, d[-1]]
    return np.c_[np.interp(s, d, curve[:, 0]), np.interp(s, d, curve[:, 1])], d[-1]

if __name__ == "__main__":
    src = sys.argv[1]; out_png = sys.argv[2] if len(sys.argv) > 2 else "survey_route.png"
    S = read_survey(src)
    pts = S[:, :2]
    keep = np.r_[True, np.hypot(*np.diff(pts, axis=0).T) > 5.0]      # drop accidental double presses
    pts = pts[keep]
    print(f"{len(S)} surveyed points ({len(S) - len(pts)} duplicates dropped); "
          f"spacing median {np.median(np.hypot(*np.diff(pts, axis=0).T)):.0f} mm, max {np.max(np.hypot(*np.diff(pts, axis=0).T)):.0f} mm")
    route, length = resample(catmull_rom(pts), SPACING)
    if len(route) > MAX_POINTS: sys.exit(f"{len(route)} points > PATH_MAX_POINTS {MAX_POINTS}")
    print(f"route: {len(route)} points every {SPACING:.0f} mm, {length:.0f} mm long; "
          f"starts at ({route[0,0]:.0f}, {route[0,1]:.0f}), ends at ({route[-1,0]:.0f}, {route[-1,1]:.0f})")

    rows = ",\n".join("    { %d, %d }" % (round(x), round(y)) for x, y in route)
    with open(os.path.join(root, "survey_route.h"), "w") as f:
        f.write("#ifndef SURVEY_ROUTE_H\n#define SURVEY_ROUTE_H\n"
                "/* Lap path surveyed on the real line, written by host_test/survey_to_route.py from "
                f"{os.path.basename(src)}\n * ({len(pts)} points averaged from the camera, Catmull-Rom spline, "
                f"resampled every {SPACING:.0f} mm). Do not edit by hand. */\n#include <stdint.h>\n"
                f"#define SURVEY_ROUTE_COUNT {len(route)}\n"
                f"static const int16_t survey_route[SURVEY_ROUTE_COUNT][2] = {{\n{rows}\n}};\n#endif\n")
    print("wrote", os.path.join(root, "survey_route.h"))

    try:                                                              # compare with the geometric path
        os.environ["NO_SURVEY"] = "1"
        from pathtool import P as G, wps
        dev = np.array([np.min(np.hypot(G[:, 0] - x, G[:, 1] - y)) for x, y in route])
        print(f"surveyed line vs geometric path: mean {dev.mean():.0f} mm, p95 {np.percentile(dev, 95):.0f} mm, max {dev.max():.0f} mm")
        import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
        fig, ax = plt.subplots(figsize=(8, 9))
        ax.plot(G[:, 0], G[:, 1], "k-", lw=.8, label="geometric path (14 waypoints)")
        sc = ax.scatter(route[:, 0], route[:, 1], c=dev, s=6, cmap="plasma", label="surveyed line (new path)")
        plt.colorbar(sc, ax=ax, label="distance to the geometric path (mm)")
        ax.plot(pts[:, 0], pts[:, 1], "o", ms=3, mfc="none", color="tab:green", label="surveyed points")
        for n, px, py in wps: ax.annotate(n, (px, py), xytext=(4, 4), textcoords="offset points")
        ax.set_aspect("equal"); ax.legend(loc="lower right"); ax.set_xlabel("x (mm)"); ax.set_ylabel("y (mm)")
        plt.tight_layout(); plt.savefig(out_png, dpi=110); print("saved", out_png)
    except Exception as e:
        print("comparison plot skipped:", e)
