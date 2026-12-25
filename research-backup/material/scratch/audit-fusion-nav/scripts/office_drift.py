"""Public office example: is the 14.5 cm check error extrapolation of one Sim(3)? Uses only the published arrays and landmarks."""
import sys, itertools
sys.path.insert(0, "/home/user/G1/fusion")
import numpy as np, json
from example import load_example, INPUTS
from alignment.floor import floor_frame, floor_similarity, foot
cfg = json.loads((INPUTS / "landmarks.json").read_text())
raw = np.load(INPUTS / "office.npz")
L = raw["lidar_xyz_mm"].astype(float) / 1000; V = raw["visual_xyz"].astype(float)
sg = floor_frame(V, cfg["visual_floor"], .04); tg = floor_frame(L, cfg["lidar_floor"], .25)
S = V[[m["visual_index"] for m in cfg["landmarks"]]]; T = np.array([foot(L, m["lidar_index"], tg)[0] for m in cfg["landmarks"]])
name = [m["name"] for m in cfg["landmarks"]]
def fit(ids):
    s, R, t = floor_similarity(S[ids], T[ids], sg, tg); e = np.linalg.norm(s * S @ R.T + t - T, axis=1) * 100; return s, R, t, e
s, R, t, e = fit([0, 1, 2]); print("published fit (0,1,2): scale", round(s, 4), "errors cm", dict(zip(name, e.round(2))))
d = np.linalg.norm(T[:, None, :2] - T[None, :, :2], axis=-1)
print("lidar positions XY:", {n: p.round(2).tolist() for n, p in zip(name, T[:, :2])})
print("fit span", round(d[:3, :3].max(), 2), "m; distance of each check from fit centroid", [round(float(np.linalg.norm(T[k, :2] - T[:3, :2].mean(0))), 2) for k in (3, 4, 5)])
s, R, t, e = fit(list(range(6))); print("fit on all six: scale", round(s, 4), "errors", e.round(2), "rmse", round(float(np.sqrt(np.mean(e**2))), 2))
print("pairwise scale (lidar distance / visual distance):")
P = (S - sg[0]) @ sg[1].T
for a, b in itertools.combinations(range(6), 2):
    dl, dv = np.linalg.norm(T[a, :2] - T[b, :2]), np.linalg.norm(P[a, :2] - P[b, :2]); print(f"   {name[a]} - {name[b]}: {dl:.3f} m, scale {dl/dv:.3f}")
cam = raw["cameras"][:, 0]; s, R, t, _ = fit([0, 1, 2]); C = s * cam @ R.T + t
print("camera path length", round(float(np.linalg.norm(np.diff(C, axis=0), axis=1).sum()), 2), "m; straight", round(float(np.linalg.norm(C[-1] - C[0])), 2), "m; camera height above lidar floor", np.percentile(C[:, 2], [0, 50, 100]).round(2))
