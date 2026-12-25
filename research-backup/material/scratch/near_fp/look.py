import numpy as np
z = np.load("/tmp/claude-0/s/952302915169/scratchpad/near_fp/near.npz"); r, c, names = z["rows"], z["can"], z["phrases"].tolist()
i, t, q, d, s, ok = r[:, 0].astype(int), r[:, 1], r[:, 2].astype(int), r[:, 3], r[:, 4], r[:, 5].astype(bool)
print("boxes >= .25 by distance: right, wrong")
for lo, hi in ((0, 1.5), (1.5, 2.5), (2.5, 4), (4, 7), (7, 30)):
    m = (d >= lo) & (d < hi) & (s >= .25); print(f"{lo}-{hi} m: {int((m & ok).sum())} right, {int((m & ~ok).sum())} wrong")
print("\nper phrase, wrong boxes >= .25 within 4 m: pictures, groups of the same place (0.7 m), longest series, best score")
for k, n in enumerate(names):
    m = (q == k) & (s >= .25) & (d < 4) & ~ok
    P = r[m, 6:9]; left = np.ones(len(P), bool); g = []
    while left.any():
        a = np.flatnonzero(left)[0]; near = left & (np.linalg.norm(P - P[a], axis=1) < .7); g.append((int(near.sum()), float(s[m][near].max()))); left &= ~near
    mt = (q == k) & (s >= .25) & (d < 4) & ok
    print(f"{n[:48]:48s} wrong {int(m.sum()):3d} in {len(set(i[m])):3d} pictures, groups {sorted(g, reverse=True)[:4]}   right {int(mt.sum())}")
print("\nchances to see a true thing (its middle open in the picture): share >= .25 / >= .12")
for lo, hi in ((0, 2), (2, 4), (4, 7), (7, 30)):
    m = (c[:, 4] >= lo) & (c[:, 4] < hi)
    if m.any(): print(f"{lo}-{hi} m: {int(m.sum())} chances, {np.mean(c[m, 5] >= .25):.2f} / {np.mean(c[m, 5] >= .12):.2f}")
for k in range(10):
    m = c[:, 2] == k; print(f"{names[k][:48]:48s} {int(m.sum()):3d} chances, {np.mean(c[m, 5] >= .25) if m.any() else np.nan:.2f} / {np.mean(c[m, 5] >= .12) if m.any() else np.nan:.2f}, best {c[m, 5].max() if m.any() else 0:.2f}")
