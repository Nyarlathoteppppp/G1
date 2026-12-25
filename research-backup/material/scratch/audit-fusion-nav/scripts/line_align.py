"""Position-only Umeyama on a nearly straight path: how well is the roll about the path determined? Uses the published Map2 centres."""
import csv, numpy as np
r = list(csv.DictReader(open('/home/user/G1/map2/results/trajectory.csv')))
P = np.array([[float(x[k]) for k in ('x_relative', 'y_relative', 'z_relative')] for x in r])[:53]
rng = np.random.default_rng(0)
span = np.linalg.norm(P[:, None] - P[None], axis=-1).max()
def align(x, y):
    a, b = x - x.mean(0), y - y.mean(0); U, s, Vt = np.linalg.svd(a.T @ b); H = U @ np.diag([1, 1, np.linalg.det(U @ Vt)]) @ Vt; return H
for pct in (0.5, 1, 2, 5, 10):
    # smooth (random-walk) disagreement between two trackers, scaled to the given share of the baseline span
    ang = []
    for _ in range(400):
        w = np.cumsum(rng.normal(size=P.shape), 0); w -= w.mean(0); w *= pct / 100 * span / np.sqrt((w**2).sum(1).mean())
        H = align(P, P + w); ang.append(np.degrees(np.arccos(np.clip((np.trace(H) - 1) / 2, -1, 1))))
    print(f"smooth disagreement {pct:4.1f}% of span -> fitted rotation error median {np.median(ang):.1f} deg, P90 {np.percentile(ang, 90):.1f} deg")
