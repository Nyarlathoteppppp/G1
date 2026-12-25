"""edge_plan.grid_from_points on the PUBLIC single-station office sample (1/12 subsample) and on synthetic noisy floors."""
import sys
sys.path.insert(0, "/home/user/G1/fusion")
import numpy as np
from scipy.ndimage import label, distance_transform_edt
from edge_plan import grid_from_points
from planner import clearance, STEP
d = np.load("/home/user/G1/examples/office.npz")
P = d["lidar_xyz_mm"].astype(np.float32) / 1000
print("office lidar", P.shape, "min", P.min(0), "max", P.max(0))
h = np.histogram(P[(np.abs(P[:, 2]) < .3), 2], bins=np.arange(-.3, .31, .02))
print("z histogram near floor (bin 2 cm):", dict(zip([f"{b:+.2f}" for b in h[1][:-1]], h[0].tolist())))

def analyse(P, bounds, label_, floor=0.0, r=300, verbose=True):
    g = grid_from_points(P, "x", bounds, floor_m=floor)
    G = np.array([list(l) for l in g["ground"]]) == "1"
    l, b, rr, t = bounds
    xy = P[:, :2]; w = (rr - l) // STEP; hh = (t - b) // STEP
    m = np.all((xy >= np.array([l, b]) / 1000) & (xy < np.array([rr, t]) / 1000), 1)
    c = np.floor((xy[m].astype(float) * 1000 - [l, b]) / STEP).astype(int); pos = c[:, 1] * w + c[:, 0]; z = P[m, 2] - floor
    fl = np.bincount(pos[np.abs(z) <= .03], minlength=hh * w)
    oc = np.bincount(pos[(z > .03) & (z <= 1.9)], minlength=hh * w)
    seen = (fl > 0) | (oc > 0)
    D = clearance(G)
    ok = D >= r
    lab, n = label(ok)
    big = np.bincount(lab.ravel())[1:].max() if n else 0
    a = STEP**2 / 1e6
    print(f"[{label_}] cells {hh*w}, observed {seen.sum()} | floor>=3: {(fl>=3).sum()}, floor 1-2 (rejected): {((fl>0)&(fl<3)).sum()} | occupied {(oc>0).sum()}, of which 1-2 pts {((oc>0)&(oc<3)).sum()}, and also floor>=3: {((oc>0)&(fl>=3)).sum()}, of those with only 1-2 pts {((oc>0)&(oc<3)&(fl>=3)).sum()}")
    print(f"      free cells {G.sum()} = {G.sum()*a:.2f} m2 | after {r} mm radius: {ok.sum()} cells = {ok.sum()*a:.2f} m2, components {n}, largest {big*a:.2f} m2")
    return G, fl, oc
b = (-4000, -4000, 4000, 4000)
G, fl, oc = analyse(P, b, "office public sample 8x8 m")
for r in (150, 200, 250, 300): analyse(P, b, f"radius {r}", r=r)

# relaxations, one at a time, same data
def variant(fl, oc, fmin, omin, r, name, close_unknown=False):
    F = fl >= fmin; O = oc >= omin
    G = (F & ~O).reshape(160, 160)
    if close_unknown: G = (~O).reshape(160, 160) & (distance_transform_edt(~F.reshape(160, 160)) <= 2)
    ok = clearance(G) >= r; lab, n = label(ok); big = np.bincount(lab.ravel())[1:].max() if n else 0
    print(f"   variant {name:52s} free {G.sum()*.0025:6.2f} m2, r={r}: {ok.sum()*.0025:5.2f} m2, comps {n}, largest {big*.0025:.2f} m2")
for r in (200, 300):
    variant(fl, oc, 3, 1, r, "as published (floor>=3, any obstacle point)")
    variant(fl, oc, 1, 1, r, "floor>=1")
    variant(fl, oc, 3, 3, r, "obstacle needs >=3 points")
    variant(fl, oc, 1, 3, r, "floor>=1, obstacle>=3")
    variant(fl, oc, 1, 3, r, "floor>=1 dilated 10 cm, obstacle>=3", True)
