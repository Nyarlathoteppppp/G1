from common import *
from realtime.geometry import transform, inv
rows = []; show = []
for f in sorted(glob.glob(A + "rec/*.pkl")):
    o = full(f); C = o.d["calls"]; since = {}; last = {}
    for i, c in enumerate(C):
        t = o.t[i]
        if t < 6.2: continue
        for j in (0, 2):
            p, v = o.P[i, j], o.V[i, j]; u = v / np.linalg.norm(v)
            if j not in since or since[j][0] @ u < .9: since[j] = (u, t)
            K = [k for k in c["tracks"] if np.linalg.norm(k[0] + k[1] * (t - k[4]) - p) < .5]
            r = np.linalg.norm(p - o.q[i, :2])
            if not K or r > 3 or t - since[j][1] < 1.0: last.pop(j, None); continue
            k = min(K, key=lambda k: np.linalg.norm(k[0] + k[1] * (t - k[4]) - p)); pv = last.get(j); last[j] = (np.array(k[1]), k[3], k[4])
            if pv is None or k[3] != pv[1] + 1: continue
            dv = (k[1] - pv[0]) @ u; bear = (o.q[i, :2] - p) / r; e = (k[0] - (p - v * (t - k[4])))                 # error of the filtered position at the time of the scan
            rows.append((o.seed, t, j, r, dv, (k[1] - v) @ u, e @ u, abs(bear @ u), np.hypot(*o.v[i, :2]), abs(o.v[i, 2]), k[3], np.linalg.norm(np.asarray(k[1])), c["t"] - k[4]))
R = np.array(rows); np.save(A + "jump.npy", R)
print(len(R), "steps; change of the speed along: std", R[:, 4].std().round(3), "quantiles 1 10 50 90 99 %", np.percentile(R[:, 4], [1, 10, 50, 90, 99]).round(3), "| share |dv| > 0.1:", (np.abs(R[:, 4]) > .1).mean().round(3))
for name, k, e in (("distance", 3, [0, .8, 1.2, 1.6, 2, 3]), ("robot speed", 8, [0, .1, .3, .6]), ("yaw rate", 9, [0, .1, .3, 1]), ("|cos| between line of sight and way", 7, [0, .3, .6, .9, 1.01]), ("hits", 10, [2, 10, 30, 100, 1000])):
    print(name, [(f"{a}-{b}", int(m.sum()), round(float(R[m, 4].std()), 3), round(float((np.abs(R[m, 4]) > .1).mean()), 3)) for a, b in zip(e[:-1], e[1:]) for m in [(R[:, k] >= a) & (R[:, k] < b)] if m.sum() > 5])
print("per seed", [(int(s), round(float(R[R[:, 0] == s, 4].std()), 3)) for s in np.unique(R[:, 0])])
s = 1010; m = (R[:, 0] == s) & (R[:, 1] > 26) & (R[:, 1] < 28.4); print("seed 1010, 26-28.4 s: t, distance, speed error along, position error along"); print(R[m][:, [1, 3, 5, 6]].round(3).tolist())
