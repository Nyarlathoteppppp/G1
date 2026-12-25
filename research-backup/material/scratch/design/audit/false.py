from common import *
n = f = dup = 0; near = 0; ex = {}; young = []; w1 = {"seen": 0, "stand": 0, "stand_map": 0, "stand_track": 0}
for p in sorted(glob.glob(A + "rec/*.pkl")):
    o = full(p)
    for i, c in enumerate(o.d["calls"]):
        if o.t[i] < 6.2: continue
        n += 1; K = [k for k in c["tracks"] if k[3] >= 2 and np.linalg.norm(k[1]) > .21]; used = []
        for k in K:
            d = np.linalg.norm(o.P[i] - (k[0] + k[1] * max(0, o.t[i] - k[4])), axis=1); j = int(np.argmin(d))
            if d[j] > .5:
                f += 1; r = np.linalg.norm(k[0] - o.q[i, :2]); near += r < 2.5; ex.setdefault(o.seed, []).append((round(o.t[i], 1), k[0].round(1).tolist(), round(float(np.linalg.norm(k[1])), 2), k[3], round(float(d[j]), 1)))
            elif j in used: dup += 1
            else: used.append(j)
        v1 = np.linalg.norm(o.P[i, 1] - o.P[max(0, i - 5), 1]) / .5
        if np.linalg.norm(o.P[i, 1] - o.q[i, :2]) < 2 and v1 < .02 and i > 5: w1["stand"] += 1; w1["stand_track"] += 1 in used
print("calls", n, "false tracks", f, "of these within 2.5 m", near, "doubled", dup, "| walker_1 standing within 2 m:", w1)
for s, e in ex.items(): print(s, len(e), e[:4])
