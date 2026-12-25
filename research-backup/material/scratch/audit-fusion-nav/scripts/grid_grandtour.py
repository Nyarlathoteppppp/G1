"""edge_plan + planner on a REAL mobile map: GrandTour (public, ANYmal quadruped, inverted MID-360) built by the repository's own fusion/lidar.
Ground truth for free space: the robot already walked along its trajectory."""
import sys
sys.path.insert(0, "/home/user/G1/fusion")
import numpy as np
from scipy.ndimage import label
from edge_plan import grid_from_points
from planner import clearance, astar, STEP
D = "/tmp/claude-0/s/952302915169/scratchpad/audit-lidar/out/gt1114_d0/"
P = np.load(D + "mobile.npy", mmap_mode="r", allow_pickle=False)[:, :3].astype(np.float32); S = np.load(D + "support.npy", mmap_mode="r", allow_pickle=False)
T = np.loadtxt(D + "trajectory.csv", delimiter=",", skiprows=1)
xy = T[:, 2:4]
lo = np.floor(xy.min(0) - 3).astype(int) * 1000; hi = np.ceil(xy.max(0) + 3).astype(int) * 1000
b = (int(lo[0]), int(lo[1]), int(hi[0]), int(hi[1])); w = (b[2]-b[0])//STEP; h = (b[3]-b[1])//STEP
print("map", P.shape, "bounds mm", b, "cells", w, "x", h, "path", round(float(np.linalg.norm(np.diff(xy, axis=0), axis=1).sum()), 1), "m (jittery sum)")
m = np.all((P[:, :2]*1000 >= b[:2]) & (P[:, :2]*1000 < b[2:]), 1); Q = P[m]; cell = np.floor((Q[:, :2].astype(float)*1000 - b[:2])/STEP).astype(int); pos = cell[:, 1]*w + cell[:, 0]; z = Q[:, 2]
def layers(zz=z):
    fl = np.bincount(pos[np.abs(zz) <= .03], minlength=h*w); oc = np.bincount(pos[(zz > .03) & (zz <= 1.9)], minlength=h*w); hiob = np.bincount(pos[(zz > .10) & (zz <= 1.9)], minlength=h*w); return fl, oc, hiob
fl, oc, hiob = layers()
G = np.array([list(l) for l in grid_from_points(P, "gt", b)["ground"]]) == "1"
assert (G.ravel() == ((fl >= 3) & (oc == 0))).all()
tc = np.floor((xy*1000 - b[:2])/STEP).astype(int); ti = tc[:, 1], tc[:, 0]
# keep one pose every 0.25 m of travel
keep = [0]
for i in range(1, len(xy)):
    if np.linalg.norm(xy[i]-xy[keep[-1]]) >= .25: keep.append(i)
keep = np.array(keep); K = tc[keep, 1], tc[keep, 0]
def report(G, name, r=300):
    D_ = clearance(G); ok = D_ >= r; lab, n = label(ok); good = ok[K]
    # consecutive way-points 2 m apart along the walked route
    pair = [(keep[i], keep[i+8]) for i in range(0, len(keep)-8, 4)]
    con = np.mean([ok[ti[0][a], ti[1][a]] and ok[ti[0][c], ti[1][c]] and lab[ti[0][a], ti[1][a]] == lab[ti[0][c], ti[1][c]] for a, c in pair])
    print(f"{name:66s} free {G.sum()*.0025:7.1f} m2 | radius {r}: walked poses that are legal {good.mean():6.1%} | 2 m route pairs solvable {con:6.1%} | largest region {np.bincount(lab.ravel())[1:].max()*.0025 if n else 0:6.1f} m2")
    return D_
print("poses sampled", len(keep))
report(G, "repository rule: floor>=3 within 3 cm, any voxel 3 cm..1.9 m blocks")
for r in (150, 200, 250): report(G, f"   same, radius {r}", r)
# what blocks the walked corridor (all cells within 30 cm of a sampled pose)?
yy, xx = np.mgrid[:h, :w]; cor = np.zeros((h, w), bool)
for a, c in zip(*K): cor[max(0,a-6):a+7, max(0,c-6):c+7] |= (np.hypot(yy[max(0,a-6):a+7, max(0,c-6):c+7]-a, xx[max(0,a-6):a+7, max(0,c-6):c+7]-c)*STEP <= 300)
c = cor.ravel(); bad = c & ~G.ravel(); low = (oc > 0) & (hiob == 0)
print(f"corridor cells {c.sum()}; blocked {bad.sum()} ({bad.sum()/c.sum():.1%}): only low returns 3-10 cm {np.sum(bad & low)/bad.sum():.1%}, returns above 10 cm {np.sum(bad & (hiob>0))/bad.sum():.1%}, insufficient floor (<3) and no obstacle {np.sum(bad & (oc==0))/bad.sum():.1%} (of which completely unobserved {np.sum(bad & (oc==0) & (fl==0))/bad.sum():.1%})")
q = c & low; zc = z[np.isin(pos, np.flatnonzero(q)) & (z > .03)]; print("height of those low returns, cm percentiles 5/50/95:", (100*np.percentile(zc, [5, 50, 95])).round(1))
fz = z[np.isin(pos, np.flatnonzero(c)) & (np.abs(z) < .08)]; print("floor voxel z in corridor: mean %.2f cm, std %.2f cm" % (100*fz.mean(), 100*fz.std()))
# variants
report(((fl >= 3) & (hiob == 0)).reshape(h, w), "obstacle threshold 10 cm instead of 3 cm")
report(((fl >= 1) & (oc == 0)).reshape(h, w), "floor>=1")
report(((fl >= 1) & (hiob == 0)).reshape(h, w), "floor>=1, obstacle > 10 cm")
report((hiob == 0).reshape(h, w), "unknown treated as free, obstacle > 10 cm (NOT safe, bound only)")
# local ground: subtract local median floor height on a 1 m grid
gx = np.floor(Q[:, 0]).astype(int); gy = np.floor(Q[:, 1]).astype(int); k = (gx-gx.min())*10000 + gy-gy.min(); f = np.abs(z) < .10
o = np.argsort(k[f]); kk, s = np.unique(k[f][o], return_index=True); med = {a: np.median(v) for a, v in zip(kk, np.split(z[f][o], s[1:]))}
dz = z - np.array([med.get(a, 0) for a in k], np.float32)
print("local 1 m ground offsets, cm percentiles 5/50/95:", (100*np.percentile(list(med.values()), [5, 50, 95])).round(1))
fl2 = np.bincount(pos[np.abs(dz) <= .04], minlength=h*w); oc2 = np.bincount(pos[(dz > .06) & (dz <= 1.9)], minlength=h*w)
report(((fl2 >= 1) & (oc2 == 0)).reshape(h, w), "local ground reference, floor>=1 within 4 cm, obstacle > 6 cm")
report(((fl2 >= 1) & (oc2 < 2)).reshape(h, w), "same, obstacle needs >=2 voxels")
