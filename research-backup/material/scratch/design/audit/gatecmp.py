import sys, time, pickle
sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/design/audit"); from common import *
import bench2 as B2, hybrid as H
from realtime.benchmarks import encounters as E
S = [tuple(x) for x in np.load(A + "starts_crossing.npy")]; E._starts = lambda scene, n: S
var = sys.argv[1]; seeds = [int(x) for x in sys.argv[2].split(",")]
def table(name, G):
    """G: rows t, reasons, released(3), planned(3), distance of the nearest walker 0/2"""
    d = np.array([g[-1] for g in G]); rel = np.array([g[2:5] for g in G]); pl = np.array([g[5:8] for g in G]); sp = np.hypot(pl[:, 0], pl[:, 1]); pro = np.array([any(r.startswith("protective") for r in g[1]) for g in G]); stop = np.array(["protective_stop" in g[1] for g in G])
    for a, b in ((0, .8), (.8, 1.2), (1.2, 2.0), (2, 9)):
        m = (d >= a) & (d < b); k = m & (sp > .1)
        print(f"{name:18s} walker {a:3.1f}-{b:3.1f} m: rounds {m.sum():6d}, planned to move in {k.sum() / max(1, m.sum()):.2f}; of these protective field acts in {pro[k].mean():.3f}, stops in {stop[k].mean():.3f}; planned {sp[k].mean():.2f} released {np.hypot(*rel[k, :2].T).mean():.2f}")
if var == "full":
    G = []
    for f in sorted(glob.glob(A + "rec/*.pkl")):
        o = full(f); g = o.d["gate"]; tc = np.array([c["t"] for c in o.d["calls"]]) + .015
        end = o.contacts[0][0] if o.contacts and o.contacts[0][0] > 6.2 else 1e9
        for x in g:
            if x[0] < 6.5 or x[0] > min(end, o.t[-1] - .2) or x[1] != "active": continue
            i = np.searchsorted(tc, x[0], "right") - 1; j = np.argmin(np.abs(o.t - x[0]))
            G.append((x[0], x[2], *x[3:6], *o.cmd[i], np.linalg.norm(o.P[j][[0, 2]] - o.q[j, :2], axis=1).min()))
    table("full", G)
else:
    G = []; t0 = time.time()
    for s in seeds:
        if time.time() - t0 > 85: print("stopped before", s); break
        L = []; kw = dict(hook=H.Real(s, 1), live=H.Live) if var == "real" else {}
        r = B2.run("crossing", s, B2.BENCH if var == "bench" else B2.FULL, noise=1, glog=L, **kw)
        end = min([t for t, b in zip(r["t_body"], r["body"]) if b < 0] + [1e9])
        for x in L:
            if x[0] < 6.5 or x[0] > end or x[1] != "active": continue
            q = np.array(x[9:12]); G.append((x[0], x[2], *x[3:6], *x[6:9], min(np.hypot(*(np.array(x[12:14]) - q[:2])), np.hypot(*(np.array(x[14:16]) - q[:2])))))
    table(var, G)
