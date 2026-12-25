from common import *
from realtime.geometry import inv, transform
dv, dp, dy, trk, tv, miss, act = [], [], [], [], [], [], []
lost = {0: 0, 2: 0}; nn = 0; gate = []
for f in sorted(glob.glob(A + "rec/*.pkl")):
    o = full(f); G = o.d["T_true_odom"]; C = o.d["calls"]; a0 = np.arctan2(G[1, 0], G[0, 0]); g = o.d["gate"]; gt = np.array([x[0] for x in g]); gv = np.array([x[3:6] for x in g])
    ex = np.array(o.d["executed"])
    for i, c in enumerate(C):
        if o.t[i] < 6.5 or i + 1 >= len(C): continue
        dv.append(np.asarray(c["vel"]) - c["vtrue"])                                                      # both in the body frame; vel is the prediction for now + 0.08 s
        k = np.interp(o.t[i] + .08, o.t, np.arange(len(o.t))); lo = int(k); fr = k - lo; p = o.q[lo] * (1 - fr) + o.q[min(lo + 1, len(o.t) - 1)] * fr
        w = transform(G, np.array([[c["pose"][0], c["pose"][1], 0.]]))[0, :2]; cs, sn = np.cos(p[2]), np.sin(p[2]); e = w - p[:2]; dp.append((cs * e[0] + sn * e[1], -sn * e[0] + cs * e[1]))
        for j in (0, 2):
            d = o.P[i, j] - o.q[i, :2]
            if np.linalg.norm(d) > 3: continue
            T = [(np.linalg.norm(k[0] + k[1] * max(0, o.t[i] - k[4]) - o.P[i, j]), k) for k in c["tracks"] if k[3] >= 2 and np.linalg.norm(k[1]) > .21]
            nn += 1
            if not T or min(T, key=lambda x: x[0])[0] > .5: lost[j] += 1; miss.append((o.seed, round(o.t[i], 2), j)); continue
            e, k = min(T, key=lambda x: x[0]); trk.append(((k[0] + k[1] * max(0, o.t[i] - k[4]) - o.P[i, j]) @ (o.V[i, j] / np.linalg.norm(o.V[i, j])), np.linalg.norm(k[1] - o.V[i, j]), np.sqrt(k[5] / 2), k[2]))
        near = np.linalg.norm(o.P[i][[0, 2]] - o.q[i, :2], axis=1).min()
        m = (gt > o.t[i] + .03) & (gt < o.t[i] + .125)
        if m.any(): r = gv[m].mean(0); gate.append((near, np.hypot(*(np.asarray(c["cmd"])[:2])), np.hypot(*r[:2]), np.hypot(*(r[:2] - np.asarray(c["cmd"])[:2]))))
dv, dp, trk, gate = map(np.array, (dv, dp, trk, gate))
print("velocity given to the planner minus true one now: mean", dv.mean(0).round(3), "std", dv.std(0).round(3))
print("pose given to the planner minus true pose at now + 0.08 s: ahead, left mean", dp.mean(0).round(3), "std", dp.std(0).round(3), "p99 abs", np.percentile(np.abs(dp), 99, axis=0).round(3))
print("track (as the navigator extrapolates it to now) minus person, along the way: mean", trk[:, 0].mean().round(3), "std", trk[:, 0].std().round(3), "| speed error mean", trk[:, 1].mean().round(3), "p95", np.percentile(trk[:, 1], 95).round(2), "| sigma_v given", np.percentile(trk[:, 2], [5, 50, 95]).round(2), "| radius", np.percentile(trk[:, 3], [5, 50, 95]).round(2))
print("walkers 0, 2 within 3 m without a usable track:", lost, "of", nn, miss[:30])
for a, b in ((0, .8), (.8, 1.2), (1.2, 2), (2, 9)):
    m = (gate[:, 0] >= a) & (gate[:, 0] < b); print(f"walker {a}-{b} m: n {m.sum()} planned {gate[m, 1].mean():.3f} released {gate[m, 2].mean():.3f}, gate changes it by > 0.15 m/s in {(gate[m, 3] > .15).mean():.3f}")
