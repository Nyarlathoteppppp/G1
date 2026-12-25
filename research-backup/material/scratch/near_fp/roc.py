import json, numpy as np
z = np.load("/tmp/claude-0/s/952302915169/scratchpad/near_fp/near.npz"); r, c, names = z["rows"], z["can"], z["phrases"].tolist()
truth = json.load(open("/home/user/work/semantic_memory/out2/truth.json"))
i, t, q, d, s, ok = r[:, 0].astype(int), r[:, 1], r[:, 2].astype(int), r[:, 3], r[:, 4], r[:, 5].astype(bool)
absent = np.array([k for k, n in enumerate(names) if not truth.get(n)]); present = np.array([k for k, n in enumerate(names) if truth.get(n)])
print("341 pictures; pictures with a wrong box within D for a phrase (sum over phrases)")
for D in (2.0, 4.0):
    for th in (.12, .15, .18, .2, .25, .3):
        m = (d < D) & (s >= th) & ~ok
        a = np.isin(q, absent) & m; p = np.isin(q, present) & m
        print(f"  D {D} th {th}: absent ({len(set(absent))} phrases) {len(set(zip(i[a], q[a])))}, present ({len(present)}) {len(set(zip(i[p], q[p])))}; right {len(set(zip(i[(d < D) & (s >= th) & ok], q[(d < D) & (s >= th) & ok])))}")
print("chances to see the true thing, share above the threshold")
for lo, hi in ((0, 2), (2, 3), (3, 4), (4, 7)):
    m = (c[:, 4] >= lo) & (c[:, 4] < hi); print(f"  {lo}-{hi} m, {int(m.sum())}: " + " ".join(f"{th}:{np.mean(c[m, 5] >= th):.2f}" for th in (.12, .15, .18, .2, .25, .3)))
w = (d < 4) & (s >= .12) & ~ok & np.isin(q, absent)
for k in np.unique(q[w]): print("absent", names[k], int((w & (q == k)).sum()), round(float(s[w & (q == k)].max()), 3))
