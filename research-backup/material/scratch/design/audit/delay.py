from common import *
import sys
A1, A2, A3, SW = [], [], [], []
for f in sorted(glob.glob(A + "rec/*.pkl")):
    o = full(f); C = o.d["calls"]
    A1 += [c["t"] - c["scan"] for c in C]
    g = np.array([[x[0], *x[3:6]] for x in o.d["gate"]]); e = np.array(o.d["executed"])
    # a new command of the gate and when the robot obeys it
    ch = np.nonzero(np.any(np.abs(np.diff(g[:, 1:], axis=0)) > 1e-9, 1))[0] + 1
    for i in ch[::7]:
        k = np.nonzero((np.abs(e[:, 1:] - g[i, 1:]).max(1) < 1e-9) & (e[:, 0] >= g[i, 0]))[0]
        if len(k) and e[k[0], 0] - g[i, 0] < .2: A2.append(e[k[0], 0] - g[i, 0])
    # sway: true body velocity while standing by command for a while, and while walking straight
    tr = o.d["trace"]
    c = np.hypot(tr[:, 7], tr[:, 8])
    for i in range(12, len(tr)):
        if (c[i - 12:i + 1] < .02).all() and (np.abs(tr[i - 12:i + 1, 9]) < .05).all() and tr[i, 0] > 6.5: SW.append(("stand", *tr[i, 4:7]))
        elif (np.abs(tr[i - 12:i + 1, 7] - .5) < .06).all() and (np.abs(tr[i - 12:i + 1, 8]) < .05).all() and (np.abs(tr[i - 12:i + 1, 9]) < .1).all(): SW.append(("walk", *tr[i, 4:7]))
print("scan to plan", np.percentile(A1, [1, 50, 99]).round(3), "gate to robot", np.percentile(A2, [5, 50, 95]).round(3), len(A2))
for k in ("stand", "walk"):
    v = np.array([x[1:] for x in SW if x[0] == k]); print(k, len(v), "mean", v.mean(0).round(3), "std", v.std(0).round(3), "p5 p95 across", np.percentile(v[:, 1], [5, 95]).round(3))
