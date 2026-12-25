"""How sensitive are 'median nearest-surface distance' and the '>=55% within 10 cm' gate to a KNOWN misregistration?
Public office LiDAR sample split in two halves: one is the map, the other plays the visual samples (perfect geometry, true shift known)."""
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
P = np.load("/home/user/G1/examples/office.npz")["lidar_xyz_mm"].astype(float) / 1000
rng = np.random.default_rng(0)
m = rng.random(len(P)) < .5
A, B = P[m], P[~m]
tree = cKDTree(A)
# keep non-horizontal surfaces like align.samples / evaluate.py do
kd = cKDTree(P); 
def normals(Q):
    d, j = kd.query(Q, k=12); q = P[j] - P[j].mean(1, keepdims=True); w, V = np.linalg.eigh(np.swapaxes(q, 1, 2) @ q); return V[:, :, 0]
B = B[(B[:, 2] > .2) & (B[:, 2] < 2.4)]; B = B[rng.choice(len(B), 40000, replace=False)]
n = normals(B); B = B[np.abs(n[:, 2]) < .75]
print("map points", len(A), "samples", len(B), "baseline median NN", f"{100*np.median(tree.query(B)[0]):.2f} cm")
# virtual camera footprints: samples inside a 62.7 deg horizontal wedge, 0.6-6 m, from positions inside the room
views = []
while len(views) < 60:
    o = np.array([rng.uniform(.5, 7), rng.uniform(-4, 4), 1.5]); yaw = rng.uniform(-np.pi, np.pi); d = B - o; r = np.hypot(d[:, 0], d[:, 1])
    a = (np.arctan2(d[:, 1], d[:, 0]) - yaw + np.pi) % (2*np.pi) - np.pi; s = np.flatnonzero((np.abs(a) < np.deg2rad(31)) & (r > .6) & (r < 6))
    if len(s) > 300: views.append((o, s))
print("true error        | true median displacement | median NN dist | P90 NN | <10cm | views passing >=55% gate")
def report(name, f):
    d = tree.query(f(B))[0]; true = np.linalg.norm(f(B) - B, axis=1); ok = np.mean([(d[s] < .10).mean() >= .55 for _, s in views])
    print(f"{name:18s}| {100*np.median(true):20.1f} cm | {100*np.median(d):11.2f} cm | {100*np.percentile(d,90):5.1f} | {np.mean(d<.1):5.1%} | {ok:.0%}")
report("none", lambda x: x)
for s in (.05, .10, .15, .20, .30, .50):
    rs = []
    for ang in np.arange(0, 360, 45):
        v = s * np.array([np.cos(np.deg2rad(ang)), np.sin(np.deg2rad(ang)), 0]); d = tree.query(B + v)[0]
        rs.append((np.median(d), np.percentile(d, 90), np.mean(d < .1), np.mean([(d[q] < .10).mean() >= .55 for _, q in views])))
    rs = np.mean(rs, 0); print(f"shift {100*s:3.0f} cm (8 dir)| {100*s:20.1f} cm | {100*rs[0]:11.2f} cm | {100*rs[1]:5.1f} | {rs[2]:5.1%} | {rs[3]:.0%}")
ctr = B.mean(0)
for a in (1, 2, 4):
    R = Rotation.from_euler("z", a, degrees=True).as_matrix(); report(f"yaw {a} deg", lambda x: (x - ctr) @ R.T + ctr)
for k in (.98, .95): report(f"scale {k}", lambda x: (x - ctr) * k + ctr)
