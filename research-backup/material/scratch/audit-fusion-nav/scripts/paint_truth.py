import sys, time, tempfile, io, contextlib
import numpy as np
from scene import *
from sitefusion.paint import visible, paint
rng = np.random.default_rng(0)
xyz, face, col = surface_points(.025, .008)
c, R = path(40)
print("synthetic lidar points", len(xyz), "frames", len(c), "HFOV", round(np.degrees(2*np.arctan(W/2/F)), 1), "VFOV", round(np.degrees(2*np.arctan(H/2/F)), 1))
D, I, FC = zip(*[render(a, b) for a, b in zip(c, R)])
D = np.stack(D)
base = tempfile.mkdtemp(dir="/tmp/claude-0/s/952302915169/scratchpad/audit-fusion-nav")
kinds = {"floor": face == 4, "ceiling": face == 5, "walls": face < 4, "furniture": face >= 10}

def truth_visible(i):
    p = (xyz - c[i]) @ R[i]; z = p[:, 2]
    with np.errstate(divide="ignore", invalid="ignore"): uv = p[:, :2] / z[:, None] * F + [W/2, H/2]
    ins = (z > .6) & (uv[:, 0] >= 2) & (uv[:, 0] < W-2) & (uv[:, 1] >= 2) & (uv[:, 1] < H-2) & (np.linalg.norm(xyz - c[i], axis=1) < 7.5)
    rows = np.flatnonzero(ins)
    # exact visibility: cast a ray to the point itself
    d = xyz[rows] - c[i]; t, _ = cast(c[i], d)
    return rows, z[rows], uv[rows], t > 1 - .04 / np.linalg.norm(d, axis=1)

# ---- P1: which gate removes truly visible points, by surface and stride
from scipy.ndimage import maximum_filter, minimum_filter
for stride in (1, 2):
    acc = {k: np.zeros(6) for k in kinds}; far = {}
    for i in range(0, 40, 4):
        rows, z, uv, vis = truth_visible(i)
        depth = D[i][::stride, ::stride]
        x, y = np.rint(uv / stride).astype(int).T; x = np.minimum(x, depth.shape[1]-1); y = np.minimum(y, depth.shape[0]-1)
        front = np.full(depth.shape, np.inf); np.minimum.at(front, (y, x), z)
        nearest = minimum_filter(front, size=3)[y, x]
        span = (maximum_filter(depth, 3) - minimum_filter(depth, 3))[y, x]; gap = np.abs(depth[y, x] - z)
        g = [span < .12, gap <= .06, z <= nearest + .08]
        for k, m in kinds.items():
            q = vis & m[rows]
            acc[k] += [q.sum(), (q & ~g[0]).sum(), (q & ~g[1]).sum(), (q & ~g[2]).sum(), (q & g[0] & g[1] & g[2]).sum(), (~vis & m[rows] & g[0] & g[1] & g[2]).sum()]
        q = vis & kinds["floor"][rows]
        for lo in range(1, 8):
            s = q & (z >= lo) & (z < lo+1); a = far.setdefault(lo, [0, 0]); a[0] += s.sum(); a[1] += (s & g[0] & g[1] & g[2]).sum()
    print(f"P1 stride {stride} (perfect pose/depth). Share of truly visible in-range points rejected by each gate:")
    for k, a in acc.items(): print(f"   {k:10s} visible {int(a[0]):7d}  span {a[1]/a[0]:6.1%}  gap {a[2]/a[0]:6.1%}  zbuffer {a[3]/a[0]:6.1%}  accepted {a[4]/a[0]:6.1%}  wrongly accepted occluded {int(a[5])}")
    print("   floor acceptance by axial depth:", {f"{k}-{k+1} m": f"{b/a:.0%}" for k, (a, b) in far.items() if a > 50})
np.savez(base + "/cache.npz", D=D)
print("tmp", base)
