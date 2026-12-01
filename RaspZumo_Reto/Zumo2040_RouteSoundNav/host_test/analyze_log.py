#!/usr/bin/env python3
"""Analyzes a run log dumped by the Zumo ('d' over USB serial).
Usage: analyze_log.py serial_capture.txt [out.png]
Only lines starting with 'L,' are used; any other console output is ignored."""
import io, sys
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import ctypes
from pathtool import *

src, out = sys.argv[1], (sys.argv[2] if len(sys.argv) > 2 else "analysis.png")
raw = open(src, errors="replace").read().splitlines()
meta = [l.strip() for l in raw if l.startswith("#META")]
# Use the last complete dump (the log may have been dumped more than once).
blocks, cur = [], None
for l in raw:
    if l.startswith("#LOG_BEGIN"): cur = []
    elif l.startswith("#LOG_END") and cur is not None: blocks.append(cur); cur = None
    elif cur is not None and l.startswith("L,"): cur.append(l.strip())
if cur: blocks.append(cur)  # dump cut off before #LOG_END
lines = blocks[-1] if blocks else [l.strip() for l in raw if l.startswith("L,")]
if len(blocks) > 1: print(f"note: {len(blocks)} dumps in the file, using the last one")
HEADER = "t_ms,x_mm,y_mm,angle_ddeg,seq,pivot,path_idx,xte_mm,alpha_ddeg,curvature,speed,cmd_l,cmd_r,enc_l,enc_r,trim_l,trim_r"
hdr = [l[2:].strip() for l in raw if l.startswith("L,t_ms")]
HEADER = hdr[-1] if hdr else HEADER   # newer firmware adds est_x,est_y,est_ang,cam,age_ms,cam_err
rows = [l[2:] for l in lines if not l.startswith("L,t_ms")]
df = pd.read_csv(io.StringIO(HEADER + "\n" + "\n".join(rows)), on_bad_lines="skip")
df = df.apply(pd.to_numeric, errors="coerce").dropna().reset_index(drop=True)
df = df[df.t_ms.diff().fillna(1) > 0].reset_index(drop=True)
NEW = "cam" in df.columns   # rows every 50 ms + one per camera sample; control ran every 10 ms on the estimate
if NEW:
    # cross-track of the CAMERA pose (the ground truth) against the path, on camera rows only
    cam = df[df.cam == 1].reset_index(drop=True)
    cam_xte = np.array([np.min(np.hypot(P[:, 0] - a, P[:, 1] - b)) for a, b in zip(cam.x_mm, cam.y_mm)])
t = (df.t_ms - df.t_ms.iloc[0]) / 1000.0
dt = df.t_ms.diff().iloc[1:] / 1000.0
xte_signed = df.xte_mm.copy(); df["xte_mm"] = df.xte_mm.abs()  # older logs were unsigned
s_path = P[df.path_idx.clip(0, len(P) - 1), 2]

print(meta[0] if meta else "(no META)")
print(f"samples {len(df)}, duration {t.iloc[-1]:.1f} s")
if NEW:
    cdt = cam.t_ms.diff().iloc[1:]
    print(f"camera samples: {len(cam)}, period median {cdt.median():.0f} ms, p95 {cdt.quantile(.95):.0f} ms, max {cdt.max():.0f} ms")
    print(f"pose age (camera + Wi-Fi + CAN): median {cam.age_ms.median():.0f} ms, p5 {cam.age_ms.quantile(.05):.0f}, p95 {cam.age_ms.quantile(.95):.0f} ms")
    print(f"estimate vs camera at the camera instant: median {cam.cam_err.median():.0f} mm, p95 {cam.cam_err.quantile(.95):.0f} mm, max {cam.cam_err.max():.0f} mm")
    print(f"cross-track of the camera pose: mean {cam_xte.mean():.1f} mm, rms {np.sqrt((cam_xte**2).mean()):.1f} mm, p95 {np.percentile(cam_xte, 95):.1f} mm, max {cam_xte.max():.1f} mm")
    print(f"cross-track of the estimate (what the controller saw): mean {df.xte_mm.mean():.1f} mm, max {df.xte_mm.max():.1f} mm")
else:
    print(f"pose period: median {dt.median()*1000:.0f} ms, p95 {dt.quantile(.95)*1000:.0f} ms, max {dt.max()*1000:.0f} ms")
    gaps = int(((df.seq.diff() % 256) > 1).sum()); print(f"camera sequence gaps (lost samples): {gaps}")
    print(f"cross-track: mean {df.xte_mm.mean():.1f} mm, rms {np.sqrt((df.xte_mm**2).mean()):.1f} mm, max {df.xte_mm.max():.1f} mm at s={s_path[df.xte_mm.idxmax()]:.0f} mm")
print(f"cross-track bias (signed mean, + = left of path): {xte_signed.mean():.1f} mm")
print(f"pivoting samples: {int(df['pivot'].sum())} (time pivoting ~{(dt.values * df['pivot'].values[1:]).sum():.1f} s)")

# wheel response: ticks per sample vs commanded PWM (after the first sample)
d = df.iloc[1:].copy(); dts = dt.values
cl = df.cmd_l.shift(1).iloc[1:].values; cr = df.cmd_r.shift(1).iloc[1:].values  # command held over the interval
m = (np.abs(cl) > 0) & (np.abs(cr) > 0) & (df["pivot"].shift(1).iloc[1:].values == 0)
def fit(cmd, enc):
    x = cmd[m] * dts[m] * 10.0   # PWM * (dt/100ms)
    return float((x * enc[m]).sum() / (x * x).sum()) if m.any() else float("nan")
kl, kr = fit(cl, d.enc_l.values), fit(cr, d.enc_r.values)
print(f"measured encoder ticks per PWM per 100 ms: left {kl:.3f}, right {kr:.3f} (config: see META)")
print(f"left/right motor gain ratio: {kl/kr:.3f} (1.0 = matched motors)")

# encoder ticks -> mm, from the distance the camera saw
cam_dist = float(s_path.iloc[-1] - s_path.iloc[0]) if hasattr(s_path, "iloc") else float(s_path[-1] - s_path[0])  # along the path: summing noisy pose steps would inflate it
ticks = (d.enc_l.sum() + d.enc_r.sum()) / 2.0
print(f"distance along path {cam_dist:.0f} mm, mean encoder ticks {ticks:.0f} -> {cam_dist/ticks:.3f} mm/tick" if ticks else "no encoder ticks")

MMT = 0.123   # mm per encoder tick (measured)
speed_mm_s = (d.enc_l.values + d.enc_r.values) / 2.0 * MMT / dts
print(f"ground speed from encoders: mean {np.nanmean(speed_mm_s):.0f} mm/s, p95 {np.nanpercentile(speed_mm_s, 95):.0f} mm/s, peak {np.nanmax(speed_mm_s):.0f} mm/s; lap time {t.iloc[-1]:.1f} s")
slip = (np.abs(d.cmd_l.values) + np.abs(d.cmd_r.values)) / 2.0
print(f"mean command {slip.mean():.0f} PWM; samples with a wheel command >= 90% of the cap: {int(((np.abs(d.cmd_l) >= 4950) | (np.abs(d.cmd_r) >= 4950)).sum())}")
fig, ax = plt.subplots(2, 2, figsize=(14, 10))
if NEW:
    sc = ax[0, 0].scatter(cam.x_mm, cam.y_mm, c=cam_xte, s=10, cmap="plasma"); plt.colorbar(sc, ax=ax[0, 0], label="camera cross-track (mm)")
    ax[0, 0].plot(df.est_x, df.est_y, "-", color="tab:green", lw=.7, label="estimate (control)")
else:
    sc = ax[0, 0].scatter(df.x_mm, df.y_mm, c=df.xte_mm, s=8, cmap="plasma"); plt.colorbar(sc, ax=ax[0, 0], label="cross-track (mm)")
ax[0, 0].plot(P[:, 0], P[:, 1], "k-", lw=.7, label="planned path")
for n, px, py in wps: ax[0, 0].plot(px, py, "ko"); ax[0, 0].annotate(n, (px, py), xytext=(4, 4), textcoords="offset points")
ax[0, 0].set_aspect("equal"); ax[0, 0].legend(); ax[0, 0].set_title("Executed trajectory")
ax[0, 1].plot(s_path, xte_signed); ax[0, 1].axhline(0, color="k", lw=.5); ax[0, 1].set_xlabel("path arclength (mm)"); ax[0, 1].set_ylabel("cross-track (mm)"); ax[0, 1].set_title("Cross-track error along the path")
ax[1, 0].plot(t, df.cmd_l, label="cmd left"); ax[1, 0].plot(t, df.cmd_r, label="cmd right")
ax[1, 0].plot(t.iloc[1:], d.enc_l.values / dts * 0.1 * 10, "--", lw=.8, label="enc left (ticks/s /10)")
ax[1, 0].plot(t.iloc[1:], d.enc_r.values / dts * 0.1 * 10, "--", lw=.8, label="enc right (ticks/s /10)")
ax[1, 0].set_xlabel("time (s)"); ax[1, 0].legend(); ax[1, 0].set_title("Commands and wheel response")
ax[1, 1].plot(t, df.alpha_ddeg / 10, label="alpha (deg)"); ax[1, 1].plot(t, df.curvature * 1000, label="curvature x1000 (1/mm)")
ax[1, 1].set_xlabel("time (s)"); ax[1, 1].legend(); ax[1, 1].set_title("Lookahead heading error and commanded curvature")
plt.tight_layout(); plt.savefig(out, dpi=110); print("saved", out)
