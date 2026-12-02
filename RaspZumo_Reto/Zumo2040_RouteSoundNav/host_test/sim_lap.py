#!/usr/bin/env python3
"""Lap simulator with the camera timing measured on the real track (2026-12-01).
Compares the old controller (steers only when a camera sample arrives, using it as the current pose)
with the new one (pose_est.c: encoders every 10 ms + camera corrected for its age).
Uses the real path.c and pose_est.c through ctypes; the controller mirrors lap.c / drive.c.

Usage: sim_lap.py [old|new|both] [out.png]      env: CRUISE=<pwm> SEEDS=<n> and any route_config
       override as NAME=value, e.g.  ROUTE_LOOKAHEAD_MIN_MM=60 python3 sim_lap.py new

Camera / network model (from lap_baseline_5000.txt and pico_4.txt):
  camera frames every ~87 ms, processing (frame_age_ms) ~90 ms, then Wi-Fi broadcast packets are held by
  the access point until its next beacon (every 204.8 ms) -> pairs of samples every ~200 ms, 150-350 ms old.
  Old Pico: forwards the newest one on a 50 ms timer. New Pico: at once, with its age estimate."""
import ctypes, math, os, sys
import numpy as np
from pathtool import *          # path (real path.c), P, wps, order, C, K, lib

here = os.path.dirname(os.path.abspath(__file__)); root = os.path.dirname(here)
CF = C                          # route_config value, overridable from the environment (pathtool.C)

so = os.path.join(here, "__pycache__", "libpose_est_sim.so")
os.makedirs(os.path.dirname(so), exist_ok=True)
import subprocess
subprocess.check_call(["gcc", "-O2", "-shared", "-fPIC", "-o", so, os.path.join(root, "pose_est.c"),
                       os.path.join(root, "odometry.c"), "-lm"])
pe = ctypes.CDLL(so)

class Odom(ctypes.Structure): _fields_ = [("x", ctypes.c_float), ("y", ctypes.c_float), ("th", ctypes.c_float)]
H = int(open(os.path.join(root, "pose_est.h")).read().split("#define POSE_EST_HISTORY")[1].split()[0])
class PoseEst(ctypes.Structure):
    _fields_ = [("odo", Odom), ("tx", ctypes.c_float), ("ty", ctypes.c_float), ("tth", ctypes.c_float),
                ("hist_t", ctypes.c_uint32 * H), ("hist", Odom * H), ("head", ctypes.c_int), ("count", ctypes.c_int),
                ("valid", ctypes.c_bool), ("last_err_mm", ctypes.c_float), ("last_err_rad", ctypes.c_float)]
class PEParams(ctypes.Structure):
    _fields_ = [(n, ctypes.c_float) for n in ("mm_per_tick", "track_drive_mm", "track_pivot_mm", "gain_xy", "gain_th", "jump_mm")]
f = ctypes.c_float
pe.pose_est_reset.argtypes = [ctypes.POINTER(PoseEst), ctypes.c_uint32, f, f, f]
pe.pose_est_odometry.argtypes = [ctypes.POINTER(PoseEst), ctypes.POINTER(PEParams), ctypes.c_uint32, ctypes.c_int32, ctypes.c_int32]
pe.pose_est_camera.argtypes = [ctypes.POINTER(PoseEst), ctypes.POINTER(PEParams), ctypes.c_uint32, f, f, f]
pe.pose_est_get.argtypes = [ctypes.POINTER(PoseEst)] + [ctypes.POINTER(f)] * 3

# ---- robot (true) model --------------------------------------------------------------------------
KV = (0.0895, 0.0945)    # mm/s per PWM, left/right (fitted: 0.070/0.074 ticks/PWM/100ms x 0.1275 mm/tick)
TAU = 0.08               # motor response time constant, s
MMPT_TRUE, TRACK_TRUE, TRACK_PIVOT_TRUE = 0.130, 105.0, 146.0   # slightly off the estimator's values on purpose
DIFF_EFF = float(os.environ.get("DIFF_EFF", 0.80))  # wheels give this fraction of the commanded speed difference (laps of 2026-12-01)
CAM_PERIOD, FRAME_AGE, BEACON = 0.087, 0.090, 0.2048

def wrap(a): return (a + math.pi) % (2 * math.pi) - math.pi

def run(mode, seed, cruise=None):
    rng = np.random.default_rng(seed)
    kk = K
    lookmin, lookmax = CF("ROUTE_LOOKAHEAD_MIN_MM"), CF("ROUTE_LOOKAHEAD_MAX_MM")
    minspd, ref = CF("ROUTE_MIN_SPEED"), CF("ROUTE_SPEED_REF")
    piv_in, piv_out, pivspd = CF("ROUTE_PIVOT_ENTER_DDEG") / 1800 * math.pi, CF("ROUTE_PIVOT_EXIT_DDEG") / 1800 * math.pi, CF("ROUTE_PIVOT_SPEED")
    kmax, W, maxspd, maxtrim = CF("ROUTE_MAX_CURVATURE"), CF("ROUTE_TRACK_WIDTH_MM"), CF("ROUTE_MAX_SPEED"), CF("ROUTE_ENCODER_MAX_TRIM")
    tgl, tgr = (CF("ROUTE_TURN_GAIN_LEFT"), CF("ROUTE_TURN_GAIN_RIGHT")) if mode == "new" else (1.0, 1.0)
    tpp, KP, KI, MAXI = CF("ROUTE_ENCODER_TICKS_PER_PWM_100MS"), CF("ROUTE_ENCODER_KP"), CF("ROUTE_ENCODER_KI"), CF("ROUTE_ENCODER_MAX_INTEGRAL")
    prm = PEParams(CF("ROUTE_EST_MM_PER_TICK"), CF("ROUTE_EST_TRACK_MM"), C("ODOM_PIVOT_TRACK_MM"),
                   CF("ROUTE_EST_GAIN_XY"), CF("ROUTE_EST_GAIN_TH"), CF("ROUTE_EST_JUMP_MM"))
    est = PoseEst()
    x, y = P[0, 0], P[0, 1]; th = math.atan2(P[3, 1] - y, P[3, 0] - x) + math.radians(rng.normal(0, 2))
    wl = wr = 0.0; cmd = [0.0, 0.0]; enc = [0.0, 0.0]; enc_int = [0, 0]
    trim = [0.0, 0.0]; integ = [0.0, 0.0]; win = [0, 0]; req_sum = [0.0, 0.0]; req_n = 0; last_fb = 0.0
    idx, pivot = 0, False
    next_frame = rng.uniform(0, CAM_PERIOD); in_air = []      # (deliver_time, capture_time, age_at_send, pose)
    beacon_phase = rng.uniform(0, BEACON)
    pico_latest = None; pico_new = False; pico_next_tx = 0.0; seq = 0
    can_frame = None; last_seq = -1; cam_pose = None
    net_min = None
    t, dt, loop_next = 0.0, 0.001, 0.0
    traj, cam_pts, pivot_time = [], [], 0.0
    pe.pose_est_reset(ctypes.byref(est), 0, x, y, th)
    while t < 90:
        # --- camera + Wi-Fi + Pico ---
        if t >= next_frame:
            next_frame += CAM_PERIOD + rng.normal(0, 0.006)
            fa = FRAME_AGE + rng.normal(0, 0.008)
            send = t + fa
            deliver = math.ceil((send - beacon_phase) / BEACON) * BEACON + beacon_phase + 0.002
            ang = round(math.degrees(th) + rng.normal(0, 0.3))            # camera reports whole degrees
            in_air.append((deliver, t, fa, send, (x + rng.normal(0, 2), y + rng.normal(0, 2), math.radians(ang))))
        while in_air and in_air[0][0] <= t:
            deliver, cap, fa, send, pose = in_air.pop(0)
            d = t - send                                                    # arrival - camera timestamp (+ unknown offset)
            net_min = d if net_min is None else min(net_min + 0.001 * dt, d)
            age_rx = fa + (d - net_min)
            pico_latest = (pose, t, age_rx); seq += 1; pico_new = True
        if pico_latest and ((mode == "new" and pico_new) or t >= pico_next_tx):
            pico_next_tx = t + (0.1 if mode == "new" else 0.05); pico_new = False
            pose, rx, age_rx = pico_latest
            can_frame = (pose, seq, age_rx + (t - rx))
        # --- Zumo 10 ms loop ---
        if t >= loop_next:
            loop_next += 0.010
            now_ms = int(t * 1000)
            dticks = [int(enc[i]) - enc_int[i] for i in (0, 1)]; enc_int = [int(enc[0]), int(enc[1])]
            win[0] += dticks[0]; win[1] += dticks[1]
            pe.pose_est_odometry(ctypes.byref(est), ctypes.byref(prm), now_ms, dticks[0], dticks[1])
            new_sample = False
            if can_frame and can_frame[1] != last_seq:
                pose, last_seq, age = can_frame; new_sample = True; cam_pose = pose
                age_ms = int(round(age * 1000 / 20)) * 20 + 5     # 20 ms units on CAN + MCP2515 wait
                pe.pose_est_camera(ctypes.byref(est), ctypes.byref(prm), max(0, now_ms - age_ms), *pose)
                cam_pts.append((pose[0], pose[1]))
            if mode == "new":
                xs, ys, ths = f(), f(), f(); pe.pose_est_get(ctypes.byref(est), xs, ys, ths)
                px, py, pth = xs.value, ys.value, ths.value; control = True
                fb = t - last_fb >= 0.05
            else:
                control = new_sample
                if cam_pose: px, py, pth = cam_pose
                fb = control
            if control and cam_pose is not None:
                if fb:   # drive.c: PI trim on the mean request of the interval
                    scale = (t - last_fb) * 10
                    if 0 < scale <= 5:
                        for i in (0, 1):
                            mreq = req_sum[i] / req_n if req_n else 0.0
                            if abs(mreq) < 0.5: integ[i] = 0; trim[i] = 0; continue
                            dr_ = 1 if mreq > 0 else -1
                            e = abs(mreq) * tpp * scale - win[i] * dr_
                            integ[i] = max(-MAXI, min(MAXI, integ[i] + e))
                            pterm = KP * e / scale if mode == "new" else KP * e
                            trim[i] = max(-maxtrim, min(maxtrim, pterm + KI * integ[i]))
                    last_fb = t; win = [0, 0]; req_sum = [0.0, 0.0]; req_n = 0
                idx = lib.path_closest(ctypes.byref(path), f(px), f(py), idx, int(C("ROUTE_SEARCH_WINDOW_PTS")))
                xte = math.hypot(px - P[idx, 0], py - P[idx, 1])
                if idx >= path.count - 1:
                    return dict(time=t, ok=True, traj=np.array(traj), cam=np.array(cam_pts), pivot=pivot_time)
                if xte > C("ROUTE_LOST_DISTANCE_MM"):
                    return dict(time=t, ok=False, traj=np.array(traj), cam=np.array(cam_pts), pivot=pivot_time)
                v = P[idx, 4]
                ratio = min(1, max(0, (v - minspd * kk) / ((ref - minspd) * kk)))
                look = lookmin + ratio * kk * (lookmax - lookmin)
                li = lib.path_lookahead_index(ctypes.byref(path), idx, f(look))
                dx, dy = P[li, 0] - px, P[li, 1] - py
                a = wrap(math.atan2(dy, dx) - pth)
                if abs(a) > piv_in: pivot = True
                elif abs(a) <= piv_out: pivot = False
                if pivot:
                    req = [-pivspd, pivspd] if a > 0 else [pivspd, -pivspd]; trim = [0.0, 0.0]; integ = [0.0, 0.0]
                    cmd = req[:]
                else:
                    k = 2 * math.sin(a) / max(math.hypot(dx, dy), lookmin)
                    k = max(-kmax, min(kmax, k))
                    tg = tgl if k > 0 else tgr
                    req = [v * (1 - k * W * tg / 2), v * (1 + k * W * tg / 2)]
                    peak = max(abs(req[0]), abs(req[1])); lim = maxspd - maxtrim
                    if peak > lim: req = [r_ * lim / peak for r_ in req]
                    cmd = [math.copysign(max(0, abs(r_) + trim[i]), r_) if r_ else 0 for i, r_ in enumerate(req)]
                    cmd = [max(-maxspd, min(maxspd, c)) for c in cmd]
                req_sum[0] += req[0]; req_sum[1] += req[1]; req_n += 1
        # --- physics ---
        tl, tr = cmd[0] * KV[0], cmd[1] * KV[1]
        if (tl >= 0) == (tr >= 0):                  # driving: the difference is only partly achieved
            m_, d_ = (tl + tr) / 2, (tr - tl) / 2 * DIFF_EFF; tl, tr = m_ - d_, m_ + d_
        wl += (tl - wl) * dt / TAU
        wr += (tr - wr) * dt / TAU
        piv = (wl < 0) != (wr < 0)
        trk = TRACK_PIVOT_TRUE if piv else TRACK_TRUE
        ds = (wl + wr) / 2 * dt; dth = (wr - wl) / trk * dt
        x += ds * math.cos(th + dth / 2); y += ds * math.sin(th + dth / 2); th += dth
        enc[0] += wl * dt / MMPT_TRUE; enc[1] += wr * dt / MMPT_TRUE
        if pivot: pivot_time += dt
        if int(t * 1000) % 10 == 0: traj.append((x, y))
        t += dt
    return dict(time=t, ok=False, traj=np.array(traj), cam=np.array(cam_pts), pivot=pivot_time)

def xte_stats(traj):
    d = np.array([np.min(np.hypot(P[:, 0] - a, P[:, 1] - b)) for a, b in traj[::5]])
    return d.mean(), np.percentile(d, 95), d.max()

if __name__ == "__main__":
    modes = ["old", "new"] if len(sys.argv) < 2 or sys.argv[1] == "both" else [sys.argv[1]]
    seeds = int(os.environ.get("SEEDS", 5))
    res = {}
    for m in modes:
        rs = [run(m, s) for s in range(seeds)]
        res[m] = rs
        ok = [r for r in rs if r["ok"]]
        if ok:
            st = np.array([xte_stats(r["traj"]) for r in ok])
            times = np.array([r["time"] for r in ok])
            print(f"{m}: cruise {K * C('ROUTE_SPEED_REF'):.0f}  completed {len(ok)}/{seeds}  lap {times.mean():.1f} s "
                  f"(min {times.min():.1f}, max {times.max():.1f})  xte mean {st[:,0].mean():.0f} p95 {st[:,1].mean():.0f} "
                  f"max {st[:,2].max():.0f} mm  pivot {np.mean([r['pivot'] for r in ok]):.1f} s")
        else:
            print(f"{m}: cruise {K * C('ROUTE_SPEED_REF'):.0f}  completed 0/{seeds}")
    out = sys.argv[2] if len(sys.argv) > 2 else None
    if out:
        import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
        fig, ax = plt.subplots(1, len(modes), figsize=(7 * len(modes), 7), squeeze=False)
        for a, m in zip(ax[0], modes):
            r = res[m][0]
            a.plot(P[:, 0], P[:, 1], "k-", lw=.8, label="planned path")
            a.plot(r["traj"][:, 0], r["traj"][:, 1], "r-", lw=1, label="robot (true)")
            if len(r["cam"]): a.plot(r["cam"][:, 0], r["cam"][:, 1], ".", ms=3, color="tab:blue", label="camera samples received")
            for n, px_, py_ in wps: a.plot(px_, py_, "ko", ms=4); a.annotate(n, (px_, py_), xytext=(4, 4), textcoords="offset points")
            a.set_aspect("equal"); a.legend(loc="lower right"); a.set_xlabel("x (mm)"); a.set_ylabel("y (mm)")
            a.set_title(f"{m} controller: lap {r['time']:.1f} s" + ("" if r["ok"] else " (FAILED)"))
        plt.tight_layout(); plt.savefig(out, dpi=100); print("saved", out)
