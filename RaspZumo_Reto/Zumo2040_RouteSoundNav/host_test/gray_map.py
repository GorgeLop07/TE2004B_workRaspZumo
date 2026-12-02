#!/usr/bin/env python3
"""Gray-field survey (Zumo key M): download and map.

  gray_map.py capture /dev/ttyACM0 survey.txt   sends J to the Zumo and saves the #GRAYMAP dump
  gray_map.py plot survey.txt map.png           map of the reading vs position + radial fit
  gray_map.py plotall map.png a.txt b.txt ...   the same with several surveys together
  gray_map.py sheet map.png corners.txt a.txt ...  map inside the measured sheet; white corner = lightest corner
  gray_map.py grid map.png corners.txt a.txt ...   median per 20 mm cell over all passes, tape marks removed
  gray_map.py header map_grid.csv gray_map_grid.h  firmware copy of that grid (one byte per cell)

Each sample gives the pose (estimate) and the five discharge times. The floor point under sensor j is
the robot pose moved GRAY_SENSOR_FORWARD_MM ahead and LAT[j] to the left (S1 is the leftmost)."""
import math, os, sys, time
import numpy as np

LAT = [44.4, 9.5, 0.0, -9.5, -44.4]      # mm to the left of the centre line, S1..S5 (Entrega 2 measurement)


def capture(port, out, timeout_s=60):
    import serial
    s = serial.Serial(port, 115200, timeout=0.2)
    s.reset_input_buffer()
    s.write(b"j")
    lines, inside, t0 = [], False, time.time()
    buf = b""
    while time.time() - t0 < timeout_s:
        buf += s.read(65536)
        *done, buf = buf.split(b"\n")
        for raw in done:
            ln = raw.decode(errors="replace").rstrip("\r")
            if ln.startswith("#GRAYMAP_BEGIN"): inside = True
            if inside: lines.append(ln)
            if ln.startswith("#GRAYMAP_END"):
                open(out, "w").write("\n".join(lines) + "\n")
                print(f"{len(lines) - 3} samples -> {out}")
                return
    sys.exit("no #GRAYMAP_END received (is the survey finished and the Zumo idle?)")


def load(path):
    meta, rows, head = {}, [], None
    names = {"t_ms": "t", "est_x": "ex", "est_y": "ey", "est_th_ddeg": "eth", "cam_x": "cx", "cam_y": "cy",
             "cam_ang_ddeg": "cang", "timeout_mask": "tmask"}
    for ln in open(path):
        if ln.startswith("#GRAYMAP_BEGIN"):
            meta = dict(kv.split("=") for kv in ln.split()[1:])
        elif ln.startswith("G,t_ms"):
            head = [names.get(c, c) for c in ln.strip().split(",")[1:]]
        elif ln.startswith("G,"):
            rows.append([float(v) for v in ln.strip().split(",")[1:]])
    a = np.array(rows)
    d = {c: a[:, i] for i, c in enumerate(head)}
    d.setdefault("cang", np.zeros(len(a)))
    return meta, d


def floor_points(meta, d):
    # GRAY_FWD_MM overrides the value stored in the dump (the dumps up to 2026-12-02 say 35, the estimate
    # from lanes driven in opposite directions is ~51: see experimentos/gris/README.md)
    fwd = float(os.environ.get("GRAY_FWD_MM", meta.get("sensor_fwd", 35)))
    th = np.radians(d["eth"] / 10.0)
    xs, ys, vs = [], [], []
    for j, lat in enumerate(LAT):
        xs.append(d["ex"] + fwd * np.cos(th) - lat * np.sin(th))
        ys.append(d["ey"] + fwd * np.sin(th) + lat * np.cos(th))
        vs.append(d[f"s{j + 1}"])
    return np.array(xs), np.array(ys), np.array(vs)          # shape (5, n)


def load_many(paths):
    meta, parts = {}, []
    for p in paths:
        meta, d = load(p)
        parts.append(d)
    return meta, {k: np.concatenate([d[k] for d in parts]) for k in parts[0]}


def plot(path, out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from scipy.interpolate import griddata
    from scipy.optimize import least_squares
    meta, d = load_many(path if isinstance(path, list) else [path])
    X, Y, V = floor_points(meta, d)
    ok = (d["tmask"] == 0)[None, :] & (V < 4000)
    # per-sensor offset: median of (sensor - mean of the row) where the row reads alike
    row = V.mean(0)
    off = np.median(V - row[None, :], axis=1)
    Vc = V - off[:, None]
    x, y, v = X[ok], Y[ok], Vc[ok]
    print(f"{V.shape[1]} samples, {ok.sum()} floor points; reading {v.min():.0f}..{v.max():.0f} us "
          f"(median {np.median(v):.0f}); sensor offsets S1..S5 = {np.round(off).astype(int).tolist()} us")
    cam_ok = d["cam_ms"] < 400
    print(f"camera sample younger than 400 ms in {100 * cam_ok.mean():.0f} % of the samples")

    # radial model: 1000/t = A - B * |p - C|
    I = 1000.0 / v
    def res(p): return p[2] - p[3] * np.hypot(x - p[0], y - p[1]) - I
    best = None
    for cx0 in (x.min() - 300, x.max() + 300):
        for cy0 in (y.min() - 300, y.max() + 300):
            r = least_squares(res, [cx0, cy0, I.max(), 0.01])
            if best is None or r.cost < best.cost: best = r
    C = best.x
    rr = np.hypot(x - C[0], y - C[1])
    print(f"radial fit: white corner ~({C[0]:.0f}, {C[1]:.0f}) mm, 1000/t = {C[2]:.1f} - {C[3]:.4f} r, "
          f"rmse {np.sqrt(np.mean(best.fun ** 2)):.2f}")

    gx, gy = np.meshgrid(np.arange(x.min(), x.max(), 20), np.arange(y.min(), y.max(), 20))
    G = griddata((x, y), v, (gx, gy), method="linear")
    fig, ax = plt.subplots(1, 3, figsize=(17, 5.4))
    sc = ax[0].scatter(x, y, c=v, s=4, cmap="gray_r", norm=matplotlib.colors.LogNorm(max(v.min(), 20), v.max()))
    ax[0].plot(d["ex"], d["ey"], "r-", lw=0.6, label="estimate")
    ax[0].plot(d["cx"][cam_ok], d["cy"][cam_ok], ".", ms=1.5, color="tab:blue", label="camera")
    plt.colorbar(sc, ax=ax[0], label="reading [us] (log)")
    ax[0].set_title("Floor points (each sensor)"); ax[0].legend(fontsize=8)
    im = ax[1].imshow(G, origin="lower", extent=[gx.min(), gx.max(), gy.min(), gy.max()], cmap="gray_r",
                      norm=matplotlib.colors.LogNorm(max(np.nanmin(G), 20), np.nanmax(G)))
    cs = ax[1].contour(gx, gy, G, levels=8, colors="tab:orange", linewidths=0.8)
    ax[1].clabel(cs, fmt="%.0f", fontsize=7)
    ax[1].plot([C[0]], [C[1]], "o", mfc="none", mec="tab:blue", ms=12, mew=2)
    plt.colorbar(im, ax=ax[1], label="reading [us]")
    ax[1].set_title("Gray map (20 mm grid)")
    for a in ax[:2]:
        a.set_aspect("equal"); a.set_xlabel("x camera [mm]"); a.set_ylabel("y camera [mm]")
    ax[2].scatter(rr, v, s=3, alpha=0.4)
    q = np.linspace(rr.min(), rr.max(), 200)
    ax[2].plot(q, 1000.0 / np.maximum(C[2] - C[3] * q, 1e-3), "r")
    ax[2].set_yscale("log"); ax[2].set_xlabel("distance to the fitted white corner [mm]"); ax[2].set_ylabel("reading [us]")
    ax[2].set_title("Reading vs radius")
    fig.tight_layout()
    fig.savefig(out, dpi=110)
    print(f"plot -> {out}")


def plot_sheet(out, corners_path, paths):
    """Map clipped to the sheet (4 corners measured with the camera). The white corner is the sheet corner
    with the lowest readings around it; the reading is shown against the distance to it (median and
    10-90 % band per 50 mm), which is the calibration curve of REQ-LOC-07."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from scipy.interpolate import griddata
    corners = np.loadtxt(corners_path, delimiter=",")
    meta, d = load_many(paths)
    X, Y, V = floor_points(meta, d)
    ok = V < 4000
    x, y, v = X[ok], Y[ok], V[ok]
    med = [np.median(v[np.hypot(x - cx, y - cy) < 150]) for cx, cy in corners]
    wc = corners[int(np.argmin(med))]
    dc = corners[int(np.argmax(med))]
    r = np.hypot(x - wc[0], y - wc[1])
    edges = np.arange(0, r.max() + 50, 50)
    mid, p50, p10, p90 = [], [], [], []
    for a, b in zip(edges[:-1], edges[1:]):
        m = (r >= a) & (r < b)
        if m.sum() >= 10:
            mid.append(0.5 * (a + b)); p50.append(np.median(v[m]))
            p10.append(np.percentile(v[m], 10)); p90.append(np.percentile(v[m], 90))
    print(f"white corner ({wc[0]:.0f}, {wc[1]:.0f}) median {min(med):.0f} us; dark corner ({dc[0]:.0f}, {dc[1]:.0f}) "
          f"median {max(med):.0f} us; {len(v)} floor points")
    x0, x1, y0, y1 = corners[:, 0].min(), corners[:, 0].max(), corners[:, 1].min(), corners[:, 1].max()
    gx, gy = np.meshgrid(np.arange(x0, x1, 15), np.arange(y0, y1, 15))
    G = griddata((x, y), v, (gx, gy), method="linear")
    fig, ax = plt.subplots(1, 2, figsize=(14, 5.6), gridspec_kw={"width_ratios": [1.15, 1]})
    norm = matplotlib.colors.LogNorm(max(np.nanmin(G), 25), np.nanpercentile(G, 99.5))
    im = ax[0].imshow(G, origin="lower", extent=[x0, x1, y0, y1], cmap="gray_r", norm=norm)
    cs = ax[0].contour(gx, gy, G, levels=[45, 50, 60, 75, 100, 130], colors="tab:orange", linewidths=0.9)
    ax[0].clabel(cs, fmt="%.0f us", fontsize=7)
    ring = np.vstack([corners[[0, 1, 2, 3, 0]]])
    order = np.argsort(np.arctan2(corners[:, 1] - corners[:, 1].mean(), corners[:, 0] - corners[:, 0].mean()))
    ring = corners[np.r_[order, order[0]]]
    ax[0].plot(ring[:, 0], ring[:, 1], "-", color="tab:blue", lw=1)
    ax[0].plot(*wc, "o", ms=10, mfc="white", mec="tab:blue", mew=2, label="white corner")
    ax[0].plot(*dc, "s", ms=9, mfc="black", mec="tab:blue", mew=2, label="dark corner")
    ax[0].set_aspect("equal"); ax[0].set_xlabel("x camera [mm]"); ax[0].set_ylabel("y camera [mm]")
    ax[0].legend(loc="upper right", fontsize=8); ax[0].set_title("Gray sheet: mean reading of the five sensors")
    plt.colorbar(im, ax=ax[0], label="discharge time [us] (log)")
    ax[1].fill_between(mid, p10, p90, alpha=0.25, label="10-90 %")
    ax[1].plot(mid, p50, "o-", ms=3, label="median")
    ax[1].set_yscale("log"); ax[1].set_xlabel("distance to the white corner [mm]"); ax[1].set_ylabel("discharge time [us]")
    ax[1].set_title("Calibration: reading vs radius"); ax[1].legend(); ax[1].grid(alpha=0.3)
    fig.tight_layout(); fig.savefig(out, dpi=110)
    np.savetxt(out.rsplit(".", 1)[0] + "_curva.csv", np.c_[mid, p50, p10, p90], delimiter=",", fmt="%.1f",
               header="r_mm,median_us,p10_us,p90_us", comments="")
    print(f"plot -> {out}")


def robust_grid(out, corners_path, paths, cell=20.0):
    """Gray map that a robot without camera can use: median of every floor point that fell in each
    cell (all passes and surveys together, sensor offsets removed), how many lanes crossed it, and the
    cells that read much darker than their neighbourhood (tape marks on the floor) replaced by the
    neighbourhood median. Writes <out>.png and <out>_grid.csv (x_mm, y_mm, median_us, raw_us, visits, tape)."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from scipy.ndimage import generic_filter
    corners = np.loadtxt(corners_path, delimiter=",")
    meta, d = load_many(paths)
    X, Y, V = floor_points(meta, d)
    off = np.median(V - V.mean(0)[None, :], axis=1)                # per-sensor offset
    lane = np.broadcast_to(d["wp"] + 1000 * np.cumsum(np.r_[0, np.diff(d["t"]) < 0]), V.shape)
    ok = V < 4000
    x, y, v, ln = X[ok], Y[ok], (V - off[:, None])[ok], lane[ok]
    x0, x1, y0, y1 = corners[:, 0].min(), corners[:, 0].max(), corners[:, 1].min(), corners[:, 1].max()
    nx, ny = int((x1 - x0) // cell) + 1, int((y1 - y0) // cell) + 1
    ix, iy = ((x - x0) // cell).astype(int), ((y - y0) // cell).astype(int)
    inside = (ix >= 0) & (ix < nx) & (iy >= 0) & (iy < ny)
    med = np.full((ny, nx), np.nan); visits = np.zeros((ny, nx), int)
    key = iy[inside] * nx + ix[inside]
    vv, ll = v[inside], ln[inside]
    order = np.argsort(key)
    key, vv, ll = key[order], vv[order], ll[order]
    starts = np.r_[0, np.flatnonzero(np.diff(key)) + 1, len(key)]
    for a, b in zip(starts[:-1], starts[1:]):
        k = key[a]
        med.flat[k] = np.median(vv[a:b])
        visits.flat[k] = len(np.unique(ll[a:b]))
    neigh = generic_filter(med, np.nanmedian, size=7, mode="nearest")
    # a dark spot inside a light area (tape); in the dark corner the gradient itself is that steep
    tape = (med > 1.4 * neigh) & (med - neigh > 15) & (neigh < 70)
    clean = np.where(tape, neigh, med)
    cov = np.isfinite(med)
    print(f"{cov.sum()} of {nx * ny} cells of {cell:.0f} mm have data ({100 * cov.mean():.0f} %); "
          f"crossed by >=2 lanes: {100 * (visits >= 2).sum() / max(cov.sum(), 1):.0f} %; tape cells: {tape.sum()}")
    gx = x0 + (np.arange(nx) + 0.5) * cell
    gy = y0 + (np.arange(ny) + 0.5) * cell
    GX, GY = np.meshgrid(gx, gy)
    rows = np.c_[GX.ravel(), GY.ravel(), clean.ravel(), med.ravel(), visits.ravel(), tape.ravel().astype(int)]
    np.savetxt(out.rsplit(".", 1)[0] + "_grid.csv", rows[np.isfinite(rows[:, 3])], delimiter=",", fmt="%.1f",
               header="x_mm,y_mm,median_us,raw_us,visits,tape", comments="")
    fig, ax = plt.subplots(1, 3, figsize=(18, 5.2))
    ext = [x0, x0 + nx * cell, y0, y0 + ny * cell]
    norm = matplotlib.colors.LogNorm(max(np.nanmin(clean), 25), np.nanpercentile(clean, 99.5))
    for a, img, title in ((ax[0], med, "Median per cell (raw)"), (ax[1], clean, "Without tape marks")):
        im = a.imshow(img, origin="lower", extent=ext, cmap="gray_r", norm=norm)
        a.set_title(title); a.set_aspect("equal"); a.set_xlabel("x camera [mm]"); a.set_ylabel("y camera [mm]")
        plt.colorbar(im, ax=a, label="discharge time [us]")
    ty, tx = np.nonzero(tape)
    ax[0].plot(gx[tx], gy[ty], "s", mfc="none", mec="tab:red", ms=5, label="tape")
    ax[0].legend(loc="upper right", fontsize=8)
    im = ax[2].imshow(np.where(cov, visits, np.nan), origin="lower", extent=ext, cmap="viridis", vmin=0, vmax=max(4, visits.max()))
    ax[2].set_title("Lanes that crossed each cell"); ax[2].set_aspect("equal"); ax[2].set_xlabel("x camera [mm]")
    plt.colorbar(im, ax=ax[2], label="lanes")
    fig.tight_layout(); fig.savefig(out, dpi=110)
    print(f"plot -> {out}")


def grid_header(grid_csv, out_h):
    """Firmware copy of the robust map: one byte per 20 mm cell (median us, tape removed, 255 cap).
    Cells without data take the value of the nearest cell that has it."""
    from scipy.ndimage import distance_transform_edt
    d = np.loadtxt(grid_csv, delimiter=",", skiprows=1)
    xs, ys = np.unique(d[:, 0]), np.unique(d[:, 1])
    cell = float(np.median(np.diff(xs)))
    nx, ny = int(round((xs[-1] - xs[0]) / cell)) + 1, int(round((ys[-1] - ys[0]) / cell)) + 1
    G = np.full((ny, nx), np.nan)
    G[np.rint((d[:, 1] - ys[0]) / cell).astype(int), np.rint((d[:, 0] - xs[0]) / cell).astype(int)] = d[:, 2]
    missing = ~np.isfinite(G)
    idx = distance_transform_edt(missing, return_distances=False, return_indices=True)
    G = G[tuple(idx)]
    q = np.clip(np.rint(G), 1, 255).astype(int)
    x0, y0 = xs[0] - cell / 2, ys[0] - cell / 2                    # lower-left corner of cell (0, 0)
    with open(out_h, "w") as f:
        f.write("/* GENERATED by host_test/gray_map.py header from %s. Do not edit by hand.\n"
                " * Gray map of the sheet: median discharge time [us] of the five sensors (offsets removed, tape\n"
                " * marks replaced) in %d mm cells; %d of %d cells filled from the nearest measured one. */\n"
                % (grid_csv.split("/")[-1], cell, missing.sum(), nx * ny))
        f.write("#ifndef GRAY_MAP_GRID_H\n#define GRAY_MAP_GRID_H\n#include <stdint.h>\n")
        f.write(f"#define GRID_X0_MM {x0:.0f}.0f\n#define GRID_Y0_MM {y0:.0f}.0f\n#define GRID_CELL_MM {cell:.0f}.0f\n")
        f.write(f"#define GRID_NX {nx}\n#define GRID_NY {ny}\n")
        f.write("static const uint8_t gray_grid[GRID_NY][GRID_NX] = {   /* [row = y][col = x], row 0 at GRID_Y0_MM */\n")
        for row in q:
            f.write("    {" + ",".join(str(v) for v in row) + "},\n")
        f.write("};\n#endif\n")
    print(f"{nx} x {ny} cells of {cell:.0f} mm from ({x0:.0f}, {y0:.0f}), {missing.sum()} filled -> {out_h}")


if __name__ == "__main__":
    if len(sys.argv) == 4 and sys.argv[1] == "capture": capture(sys.argv[2], sys.argv[3])
    elif len(sys.argv) == 4 and sys.argv[1] == "plot": plot(sys.argv[2], sys.argv[3])
    elif len(sys.argv) >= 4 and sys.argv[1] == "plotall": plot(sys.argv[3:], sys.argv[2])
    elif len(sys.argv) >= 5 and sys.argv[1] == "sheet": plot_sheet(sys.argv[2], sys.argv[3], sys.argv[4:])
    elif len(sys.argv) >= 5 and sys.argv[1] == "grid": robust_grid(sys.argv[2], sys.argv[3], sys.argv[4:])
    elif len(sys.argv) == 4 and sys.argv[1] == "header": grid_header(sys.argv[2], sys.argv[3])
    else: sys.exit(__doc__)
