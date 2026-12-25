"""Per-step cost of sitefusion.paint.visible on a ~2.05 M point synthetic map, and of an incremental alternative."""
import sys, time, tempfile
import numpy as np
from scipy.ndimage import maximum_filter, minimum_filter
from scipy.spatial import cKDTree
from PIL import Image
from scene import *
from sitefusion.paint import visible
p, f, col = surface_points(.025, .008)
tiles = [p + [14.2 * i, 7.2 * j, 0] for i in range(2) for j in range(2)]
xyz = np.concatenate(tiles)[:2048386].astype(np.float64)
print("map points", len(xyz))
c, R = path(12); D, I, _ = zip(*[render(a, b) for a, b in zip(c, R)]); D = np.stack(D)
t = time.perf_counter(); tree = cKDTree(xyz); print(f"cKDTree build {time.perf_counter()-t:.2f} s")
ds = Fake("/tmp/claude-0/s/952302915169/scratchpad/audit-fusion-nav/timing_tmp", xyz[:1000], c, R, D, I); ds.xyz = xyz; ds.tree = tree
T = {k: [] for k in ("ball query -> list", "list -> array", "project", "inside", "zbuffer", "span filters", "gates", "jpeg decode")}
for i in range(12):
    a = time.perf_counter(); L = tree.query_ball_point(c[i], 7.5); b = time.perf_counter(); T["ball query -> list"].append(b-a)
    rows = np.asarray(L, dtype=np.int64); a = time.perf_counter(); T["list -> array"].append(a-b)
    uv, z = ds.project(i, xyz[rows]); b = time.perf_counter(); T["project"].append(b-a)
    ins = (z > .6) & (uv[:, 0] >= 2) & (uv[:, 0] < W-2) & (uv[:, 1] >= 2) & (uv[:, 1] < H-2); r2, z2, uv2 = rows[ins], z[ins], uv[ins]; a = time.perf_counter(); T["inside"].append(a-b)
    x, y = np.rint(uv2).astype(int).T; fr = np.full((H, W), np.inf); np.minimum.at(fr, (y, x), z2); nr = minimum_filter(fr, size=3)[y, x]; b = time.perf_counter(); T["zbuffer"].append(b-a)
    sp = maximum_filter(D[i], size=3) - minimum_filter(D[i], size=3); a = time.perf_counter(); T["span filters"].append(a-b)
    ok = (sp[y, x] < .12) & (np.abs(D[i][y, x] - z2) <= .06) & (z2 <= nr + .08); b = time.perf_counter(); T["gates"].append(b-a)
    with Image.open(ds.frame_path(i+1)) as im: g = np.asarray(im.convert("RGB"))
    T["jpeg decode"].append(time.perf_counter()-b)
print(f"points in 7.5 m ball: {len(rows)}, in image: {ins.sum()}, accepted {ok.sum()}")
tot = 0
for k, v in T.items(): m = np.median(v) * 1e3; tot += m; print(f"   {k:20s} {m:8.1f} ms")
print(f"   sum {tot:.1f} ms per visible(); paint() calls it twice per frame -> {2*tot:.0f} ms/frame; 1219 frames x2 -> {2*tot*898/1000/60:.1f} min for 898 eligible frames")
a = time.perf_counter(); [visible(ds, k) for k in range(1, 13)]; print(f"   repository visible(): {1e3*(time.perf_counter()-a)/12:.1f} ms mean")

# --- incremental alternative 1: colour only the points of the current scan (20 k returns), pinhole projection + image lookup + voxel hash update
rng = np.random.default_rng(0)
scan = xyz[rng.choice(len(rows), 20000, replace=False)] if False else xyz[rows][rng.choice(len(rows), 20000, replace=False)]
img = g
best = []
for _ in range(20):
    a = time.perf_counter()
    q = (scan - c[11]) @ R[11]; z = q[:, 2]; k = z > .6; u = q[k, :2] / z[k, None] * F + [W/2, H/2]
    s = (u[:, 0] >= 2) & (u[:, 0] < W-2) & (u[:, 1] >= 2) & (u[:, 1] < H-2); ui = np.rint(u[s]).astype(int); rgb = img[ui[:, 1], ui[:, 0]]
    v = np.floor(scan[k][s] / .05).astype(np.int64); key = (v[:, 0] + 2**20) << 42 | (v[:, 1] + 2**20) << 21 | (v[:, 2] + 2**20)
    uq, inv = np.unique(key, return_inverse=True); acc = np.stack([np.bincount(inv, rgb[:, j]) for j in range(3)], 1)
    best.append(time.perf_counter() - a)
print(f"incremental A (scan points only, numpy, incl. voxel grouping): {1e3*np.median(best):.1f} ms for {len(scan)} returns")

# --- incremental alternative 2: re-project a rolling local voxel map (5 cm voxels, 7.5 m ball) with splat-free z-buffer
loc = xyz[rows]; vk = np.floor(loc / .05).astype(np.int64); _, idx = np.unique((vk[:, 0] + 2**20) << 42 | (vk[:, 1] + 2**20) << 21 | (vk[:, 2] + 2**20), return_index=True); loc = loc[idx].astype(np.float32)
best = []
for _ in range(10):
    a = time.perf_counter()
    q = (loc - c[11].astype(np.float32)) @ R[11].astype(np.float32); z = q[:, 2]; k = np.flatnonzero(z > .6); u = q[k, :2] / z[k, None] * F + np.float32([W/2, H/2])
    s = (u[:, 0] >= 2) & (u[:, 0] < W-2) & (u[:, 1] >= 2) & (u[:, 1] < H-2); ui = np.rint(u[s]).astype(int); zz = z[k][s]
    fr = np.full(H * W, np.inf, np.float32); o = np.argsort(-zz); fr[(ui[:, 1] * W + ui[:, 0])[o]] = zz[o]
    nr = minimum_filter(fr.reshape(H, W), size=3); vis = zz <= nr[ui[:, 1], ui[:, 0]] + .08; rgb = img[ui[vis, 1], ui[vis, 0]]
    best.append(time.perf_counter() - a)
print(f"incremental B (rolling 5 cm local map, {len(loc)} voxels): {1e3*np.median(best):.1f} ms per image")
