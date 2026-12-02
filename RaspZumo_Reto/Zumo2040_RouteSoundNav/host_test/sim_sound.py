#!/usr/bin/env python3
"""Host test of sound mode WITHOUT the camera: encoders (odometry) + five gray sensors.
Uses the real gradient.c, soundnav.c, spinscan.c and odometry.c on a simulated radial field,
with realistic errors: wrong effective track (wheel slip), 4 % encoder scale error, a different
offset on every sensor, and noise. Usage: sim_sound.py out.png [white|black|both] [seed]"""
import ctypes, math, os, re, subprocess, sys, tempfile
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
so = os.path.join(tempfile.gettempdir(), "libsound_test.so")
subprocess.check_call(["gcc", "-O2", "-shared", "-fPIC", "-o", so] +
                      [os.path.join(root, f) for f in ("gradient.c", "soundnav.c", "spinscan.c", "odometry.c")] + ["-lm"])
lib = ctypes.CDLL(so)
F = ctypes.c_float

class Win(ctypes.Structure):
    _fields_ = [("x", F * 128), ("y", F * 128), ("v", F * 128), ("count", ctypes.c_int), ("head", ctypes.c_int), ("capacity", ctypes.c_int)]
class Par(ctypes.Structure):
    _fields_ = [(n, F) for n in ("speed", "kp", "max_turn", "pivot_speed", "pivot_enter_deg", "pivot_exit_deg", "weave_pwm",
                "weave_period_s", "grad_min", "smooth", "center_x", "center_y", "half_size", "margin")]
class St(ctypes.Structure):
    _fields_ = [("dir_x", F), ("dir_y", F), ("have_dir", ctypes.c_bool), ("pivoting", ctypes.c_bool),
                ("last_gx", F), ("last_gy", F), ("have_grad", ctypes.c_bool)]
class Out(ctypes.Structure):
    _fields_ = [("left", ctypes.c_int), ("right", ctypes.c_int), ("desired_deg", F), ("error_deg", F),
                ("pivoting", ctypes.c_bool), ("at_edge", ctypes.c_bool), ("using_gradient", ctypes.c_bool)]
class Scan(ctypes.Structure):
    _fields_ = [("n", ctypes.c_int), ("theta", F * 240), ("v", (F * 5) * 240)]
class Odom(ctypes.Structure):
    _fields_ = [("x", F), ("y", F), ("th", F)]

cfg = open(os.path.join(root, "route_config.h")).read()
def C(n): return float(re.search(r"#define %s\s+(-?[0-9.]+)" % n, cfg).group(1))
P = Par(C("SOUND_SPEED"), C("SOUND_HEADING_KP"), C("SOUND_MAX_TURN"), C("SOUND_PIVOT_SPEED"), C("SOUND_PIVOT_ENTER_DEG"),
        C("SOUND_PIVOT_EXIT_DEG"), C("SOUND_WEAVE_PWM"), C("SOUND_WEAVE_PERIOD_MS") / 1000, C("SOUND_GRAD_MIN"),
        C("SOUND_DIR_SMOOTH"), C("GRAY_CENTER_X_MM"), C("GRAY_CENTER_Y_MM"), C("GRAY_FIELD_HALF_MM"), C("GRAY_EDGE_MARGIN_MM"))
WINDOW, RIDGE, FWD = int(C("SOUND_FIT_WINDOW")), C("SOUND_FIT_RIDGE"), C("GRAY_SENSOR_FORWARD_MM")
MMT, NOM_TRACK, PERIOD, SPIN_PWM, SPIN_STEP = C("ODOM_MM_PER_TICK"), C("ROUTE_TRACK_WIDTH_MM"), C("SOUND_PERIOD_MS") / 1000, C("SOUND_SPIN_PWM"), math.radians(C("SOUND_SPIN_STEP_DEG"))
MIN_SNR = C("SOUND_SPIN_MIN_SNR")
cx, cy, hs = P.center_x, P.center_y, P.half_size
white = np.array([cx - hs, cy - hs])
LAT = [44.4, 9.5, 0.0, -9.5, -44.4]          # GRAY_SENSOR_LAT_MM in route_config.h

def run(schedule, T, seed):
    rng = np.random.default_rng(seed)
    KV, TRUE_TRACK, TRUE_DRIVE_TRACK, TRUE_MMT = 0.0755, NOM_TRACK * 1.43, NOM_TRACK * 1.1, MMT * 0.96   # real pivot track ~141 mm (slip); encoder scale 4 % off
    off = np.array([12.0, 0.0, -12.0, -4.0, 6.0]) + rng.normal(0, 1.5, 5)   # V-shaped per-sensor offset, as measured (us)
    RMAX = math.hypot(2 * hs, 2 * hs)
    def sense(x, y, th):
        out = []
        for j in range(5):
            sx = x + FWD * math.cos(th) - LAT[j] * math.sin(th); sy = y + FWD * math.sin(th) + LAT[j] * math.cos(th)
            idx = 20.0 - 19.0 * math.hypot(sx - white[0], sy - white[1]) / RMAX     # reflectance index 20 (white) .. 1 (black)
            out.append(round(1000.0 / idx + off[j] + rng.normal(0, 0.7)))          # discharge time in us, 1 us resolution
        return out
    x, y, th = cx + 15, cy - 10, math.radians(89.0)
    od = Odom(); lib.odom_set(ctypes.byref(od), F(x), F(y), F(th))   # anchored by the camera at the start only
    od_track = C("ODOM_PIVOT_TRACK_MM") * 0.85   # starts wrong on purpose
    tick_l = tick_r = 0.0; carry = [0.0, 0.0]
    cmd = (0.0, 0.0); DT = 0.002; t = 0.0
    def move(cmd):
        nonlocal x, y, th, od_track
        vl, vr = cmd[0] * KV, cmd[1] * KV
        dl, dr = vl * DT, vr * DT
        trk = TRUE_TRACK if (dl < 0) != (dr < 0) and dl != 0 and dr != 0 else TRUE_DRIVE_TRACK   # slips more when pivoting
        x += (dl + dr) / 2 * math.cos(th + (dr - dl) / trk / 2); y += (dl + dr) / 2 * math.sin(th + (dr - dl) / trk / 2)
        th += (dr - dl) / trk
        carry[0] += dl / TRUE_MMT; carry[1] += dr / TRUE_MMT
        tl, tr_ = int(carry[0]), int(carry[1]); carry[0] -= tl; carry[1] -= tr_
        lib.odom_update(ctypes.byref(od), tl, tr_, F(MMT), F(NOM_TRACK * 1.1), F(od_track))

    # ---- 1) calibration spin (camera still visible: used to correct the odometry heading)
    scan = Scan(); lib.spinscan_reset(ctypes.byref(scan)); th_true0 = th; od0 = od.th
    cmd = (-SPIN_PWM, SPIN_PWM); last_s = od.th - 10.0; spin_slow = float(os.environ.get("SPIN_SLOW", "1"))
    t_spin = t
    while abs(th - th_true0) < 2 * math.pi - 0.05 and t - t_spin < 25:
        move((cmd[0] * spin_slow, cmd[1] * spin_slow)); t += DT
        if abs(od.th - last_s) >= SPIN_STEP:
            last_s = od.th
            v = (F * 5)(*sense(x, y, th)); lib.spinscan_add(ctypes.byref(scan), F(od.th), v)
    print(f"      spin took {t - t_spin:.1f} s, {scan.n} samples")
    cmd = (0, 0)
    cam_rot = (th - th_true0) * rng.normal(1.0, 0.01); od_rot = od.th - od0
    scale = cam_rot / od_rot
    offsets, gx, gy, snr = (F * 5)(), F(), F(), F()
    ok = lib.spinscan_solve(ctypes.byref(scan), F(FWD), (F * 5)(*LAT), F(scale), offsets, ctypes.byref(gx), ctypes.byref(gy), ctypes.byref(snr))
    true_dir = math.degrees(math.atan2(y - white[1], x - white[0]))   # uphill direction at the centre
    print(f"spin: odometry turned {math.degrees(od_rot):.0f} deg, camera {math.degrees(cam_rot):.0f} deg (scale {scale:.3f}); "
          f"solve ok={ok}, |g|={math.hypot(gx.value, gy.value):.2f} us/mm (units differ), snr={snr.value:.1f}, "
          f"gradient angle {math.degrees(math.atan2(gy.value, gx.value)):.0f} deg vs true {true_dir:.0f} deg")
    print("      offsets est:", [round(o) for o in offsets], " true:", [round(o - off.mean()) for o in off])
    od_track = od_track / scale
    lib.odom_set(ctypes.byref(od), F(x), F(y), F(th))
    c_est = list(offsets)

    # ---- 2) camera covered: encoders + sensors only
    w = Win(); lib.grad_reset(ctypes.byref(w), WINDOW); st = St(); lib.soundnav_reset(ctypes.byref(st)); out = Out()
    if ok and snr.value >= MIN_SNR:
        st.last_gx, st.last_gy, st.have_grad = gx.value, gy.value, True
    trace = []; next_ctl = t; t0 = t
    while t - t0 < T:
        if t >= next_ctl:
            next_ctl += PERIOD
            v = sense(x, y, th)
            for j in range(5):
                sx = od.x + FWD * math.cos(od.th) - LAT[j] * math.sin(od.th); sy = od.y + FWD * math.sin(od.th) + LAT[j] * math.cos(od.th)
                lib.grad_add(ctypes.byref(w), F(sx), F(sy), F(-1000.0 / max(v[j] - c_est[j], 5.0)))
            g1, g2, sp = F(), F(), F()
            okf = lib.grad_fit(ctypes.byref(w), F(RIDGE), ctypes.byref(g1), ctypes.byref(g2), ctypes.byref(sp))
            d = next((dd for (t1, dd) in reversed(schedule) if t - t0 >= t1), 0)
            if d == 0: cmd = (0, 0)
            else:
                lib.soundnav_step(ctypes.byref(P), ctypes.byref(st), F(t), F(od.x), F(od.y), F(math.degrees(od.th)), okf, g1, g2, d, ctypes.byref(out))
                cmd = (out.left, out.right)
        move(cmd); t += DT
        if int(t / DT) % 100 == 0: trace.append((t - t0, x, y, od.x, od.y, float(np.mean(sense(x, y, th)))))
    return np.array(trace)

mode = sys.argv[2] if len(sys.argv) > 2 else "both"
seed = int(sys.argv[3]) if len(sys.argv) > 3 else 1
sched = {"white": [(0, -1)], "black": [(0, +1)], "both": [(0, -1), (70, +1), (150, -1)]}[mode]
T = {"white": 80, "black": 80, "both": 220}[mode]
tr = run(sched, T, seed)
dw = np.hypot(tr[:, 1] - white[0], tr[:, 2] - white[1])
inside = (np.abs(tr[:, 1] - cx) <= hs + 40) & (np.abs(tr[:, 2] - cy) <= hs + 40)
print(f"mode {mode} seed {seed}: final true pos ({tr[-1,1]:.0f},{tr[-1,2]:.0f}), odometry says ({tr[-1,3]:.0f},{tr[-1,4]:.0f}); "
      f"min dist to white corner {dw.min():.0f} mm; stayed inside field (+40 mm): {inside.all()}; final reading {tr[-1,5]:.0f} us")
fig, ax = plt.subplots(1, 2, figsize=(13, 6))
xx, yy = np.meshgrid(np.linspace(cx - hs, cx + hs, 60), np.linspace(cy - hs, cy + hs, 60))
ax[0].imshow(1000.0 / (20.0 - 19.0 * np.hypot(xx - white[0], yy - white[1]) / math.hypot(2 * hs, 2 * hs)), extent=[cx - hs, cx + hs, cy - hs, cy + hs], origin="lower", cmap="gray_r")
ax[0].plot(tr[:, 1], tr[:, 2], "r", lw=1.2, label="true path"); ax[0].plot(tr[:, 3], tr[:, 4], "c--", lw=.8, label="odometry estimate")
ax[0].plot(cx, cy, "y*", ms=12); ax[0].set_aspect("equal"); ax[0].legend(); ax[0].set_title("Camera covered: encoders + gray sensors only")
ax[1].plot(tr[:, 0], tr[:, 5]); ax[1].set_xlabel("time (s)"); ax[1].set_ylabel("gray reading (us)")
plt.tight_layout(); plt.savefig(sys.argv[1] if len(sys.argv) > 1 else "sim_sound.png", dpi=100)
