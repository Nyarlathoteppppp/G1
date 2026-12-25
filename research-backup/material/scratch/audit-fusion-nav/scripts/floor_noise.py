"""Flat floor -> 2.5 cm voxel means with >=4 scans (fusion/lidar) -> edge_plan 5 cm cells. Pure noise model, no measured data.
How often does an empty, perfectly flat floor cell become 'occupied' or 'not floor' ?"""
import sys
sys.path.insert(0, "/home/user/G1/fusion")
import numpy as np
from scipy.ndimage import label
from edge_plan import grid_from_points
from planner import clearance
rng = np.random.default_rng(0)
def simulate(sigma, bias, hits, size=4.0, vox=.025, minscan=4):
    n = int(size / vox); m = rng.poisson(hits, n * n)
    col = np.repeat(np.arange(n * n), m)
    z = rng.normal(bias, sigma, len(col)); k = np.floor(z / vox).astype(int)
    key = col * 64 + (k + 32); u, inv, ct = np.unique(key, return_inverse=True, return_counts=True)
    zm = np.bincount(inv, z) / ct; keep = ct >= minscan            # every hit assumed to be from a different scan
    c = u[keep] // 64; x = (c % n + .5) * vox; y = (c // n + .5) * vox
    P = np.c_[x, y, zm[keep]].astype(np.float32)
    s = int(size * 1000)
    G = np.array([list(l) for l in grid_from_points(P, "s", (0, 0, s, s))["ground"]]) == "1"
    w = s // 50; pos = (np.floor(P[:, 1] / .05).astype(int)) * w + np.floor(P[:, 0] / .05).astype(int)
    occ = np.bincount(pos[P[:, 2] > .03], minlength=w * w) > 0; fl = np.bincount(pos[np.abs(P[:, 2]) <= .03], minlength=w * w) >= 3
    D = clearance(G)
    inner = np.s_[8:-8, 8:-8]
    return occ.mean(), (~fl).mean(), G.mean(), (D >= 300)[inner].mean()
print("sigma_z bias  hits/2.5cm column | cells marked occupied | cells without >=3 floor voxels | free | centre usable at 30 cm radius")
for sigma in (.008, .012, .016):
    for bias in (0.0, .01):
        for hits in (6, 20, 60, 200, 600):
            a = simulate(sigma, bias, hits)
            print(f"{1e3*sigma:4.0f}mm {1e3*bias:4.0f}mm {hits:6d}            | {a[0]:10.1%}            | {a[1]:12.1%}                | {a[2]:6.1%} | {a[3]:6.1%}")
