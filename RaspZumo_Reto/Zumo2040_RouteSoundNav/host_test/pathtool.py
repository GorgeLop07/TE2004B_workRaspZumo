"""Shared by sim_path.py and analyze_log.py: reads route_config.h and builds the
real path.c (the same code the Zumo runs) through ctypes."""
import ctypes, os, re, subprocess, tempfile
import numpy as np

here = os.path.dirname(os.path.abspath(__file__)); root = os.path.dirname(here)
cfg = open(os.path.join(root, "route_config.h")).read()
def C(name):  # route_config.h value; NAME=value in the environment overrides it (parameter sweeps)
    return float(os.environ.get(name, re.search(r"#define %s\s+([-0-9.]+)" % name, cfg).group(1)))
wps = [(m[0], int(m[1]), int(m[2])) for m in re.findall(r'\{\s*"(P\d+)",\s*(-?\d+),\s*(-?\d+)\s*\}', cfg)]
order = [int(x) for x in re.search(r"route_order\[ROUTE_ORDER_COUNT\] = \{([^}]*)\}", cfg).group(1).split(",")]

lib_path = os.path.join(tempfile.gettempdir(), "libpath_test.so")
subprocess.check_call(["gcc", "-O2", "-shared", "-fPIC", "-o", lib_path, os.path.join(root, "path.c"), "-lm"])
lib = ctypes.CDLL(lib_path)

class Pt(ctypes.Structure):
    _fields_ = [("x", ctypes.c_float), ("y", ctypes.c_float), ("s", ctypes.c_float),
                ("curvature", ctypes.c_float), ("speed", ctypes.c_float)]
class Path(ctypes.Structure):
    _fields_ = [("pts", Pt * 700), ("count", ctypes.c_int), ("length", ctypes.c_float)]
class Params(ctypes.Structure):
    _fields_ = [(n, ctypes.c_float) for n in ("spacing_mm", "corner_radius_mm", "cruise_speed", "min_speed",
                "slow_radius_mm", "decel_per_mm", "accel_per_mm", "end_speed")]

xy = (ctypes.c_float * 2 * len(order))()
for i, o in enumerate(order): xy[i][0], xy[i][1] = wps[o][1], wps[o][2]
# Speed scale, as in the firmware: CRUISE=<pwm> scales min speed, braking and lookahead with it.
K = float(os.environ.get("CRUISE", C("ROUTE_CRUISE_SPEED"))) / C("ROUTE_SPEED_REF")
prm = Params(C("ROUTE_PATH_SPACING_MM"), C("ROUTE_CORNER_RADIUS_MM"), C("ROUTE_SPEED_REF") * K,
             C("ROUTE_MIN_SPEED") * K, C("ROUTE_SLOW_RADIUS_MM"), C("ROUTE_DECEL_PER_MM") * K,
             C("ROUTE_ACCEL_PER_MM") * K, C("ROUTE_END_SPEED"))
path = Path()
lib.path_closest.restype = ctypes.c_int; lib.path_lookahead_index.restype = ctypes.c_int
segmap = {"S_RUN": 0, "S_UT": 1, "S_COR": 2}
segs = [segmap[m] for m in re.findall(r"\b(S_RUN|S_UT|S_COR),", cfg.split("route_segment_type")[1])]
seg = (ctypes.c_uint8 * len(segs))(*segs)
# Surveyed route (survey_route.h) when there is one, as in the firmware; NO_SURVEY=1 forces the geometric path.
sv = open(os.path.join(root, "survey_route.h")).read() if os.path.exists(os.path.join(root, "survey_route.h")) else ""
n_sv = int(re.search(r"#define SURVEY_ROUTE_COUNT\s+(\d+)", sv).group(1)) if sv else 0
if n_sv > 0 and not os.environ.get("NO_SURVEY"):
    pts_sv = [(int(a), int(b)) for a, b in re.findall(r"\{\s*(-?\d+),\s*(-?\d+)\s*\}", sv.split("= {", 1)[1])][:n_sv]
    arr = (ctypes.c_int16 * 2 * n_sv)()
    for i, (a, b) in enumerate(pts_sv): arr[i][0], arr[i][1] = a, b
    ok = lib.path_build_dense(ctypes.byref(path), arr, n_sv, ctypes.byref(prm))
else:
    ok = lib.path_build(ctypes.byref(path), xy, len(order), True, seg, ctypes.byref(prm))
assert ok, "path build failed (too many points)"
P = np.array([[p.x, p.y, p.s, p.curvature, p.speed] for p in path.pts[:path.count]])
if __name__ == "__main__": print(f"path: {path.count} points, {path.length:.0f} mm, min radius {1/np.max(np.abs(P[:,3])):.0f} mm")

