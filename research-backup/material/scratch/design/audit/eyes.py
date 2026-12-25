"""Errors of the tracks at the time of the plan, in the bench (Eyes) and with the real map: along and across the way of walkers 0 and 2, error of the velocity, change of the velocity estimate between two plans."""
import sys, time
sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/design/audit"); from common import *
import bench2 as B2, hybrid as H
from realtime.benchmarks import encounters as E
S = [tuple(x) for x in np.load(A + "starts_crossing.npy")]; E._starts = lambda scene, n: S
def stat(name, rows):
    R = np.array(rows); print(f"{name:26s} n {len(R):5d} | along {R[:, 0].mean():6.3f} std {R[:, 0].std():.3f} | across std {R[:, 1].std():.3f} | speed along {R[:, 2].mean():6.3f} std {R[:, 2].std():.3f} | speed across std {R[:, 3].std():.3f} | change of v between plans, along std {np.nanstd(R[:, 4]):.3f} across {np.nanstd(R[:, 5]):.3f} | sigma_v {np.median(R[:, 6]):.3f}")
def collect(seq, ahead=0.0):
    """seq: (t, robot, [(p, v)], tracks as (p, v, cov, t)); only persons within 3 m who have walked straight for a second"""
    out, last, since = [], {}, {}
    for t, q, P, K in seq:
        for j in (0, 2):
            p, v = P[j]; u = v / max(np.linalg.norm(v), 1e-9)
            if j not in since or (since[j][0] @ u) < .9: since[j] = (u, t)
            c = [k for k in K if np.linalg.norm(k[0] + k[1] * (t - k[3]) - p) < .5]
            if not c or np.linalg.norm(p - q) > 3 or t - since[j][1] < 1.0: last.pop(j, None); continue
            k = min(c, key=lambda k: np.linalg.norm(k[0] + k[1] * (t - k[3]) - p)); e = k[0] + k[1] * (t - k[3]) - p; w = np.array([-u[1], u[0]]); dv = k[1] - v; pv = last.get(j)
            out.append((e @ u, e @ w, dv @ u, dv @ w, np.nan if pv is None else (k[1] - pv) @ u, np.nan if pv is None else (k[1] - pv) @ w, k[2])); last[j] = np.array(k[1])
    return out
full_rows = []
for f in sorted(glob.glob(A + "rec/*.pkl"))[:8]:
    o = full(f); full_rows += collect([(o.t[i], o.q[i, :2], [(o.P[i, j], o.V[i, j]) for j in range(3)], [(k[0], k[1], np.sqrt(k[5] / 2), k[4]) for k in c["tracks"]]) for i, c in enumerate(o.d["calls"]) if o.t[i] > 6.2])
stat("full simulation", full_rows)
for name, hook in (("bench, Eyes", None), ("planar body, real tracker", H.Real)):
    rows = []; t0 = time.time()
    for s in (1010, 1015, 1026, 1032):
        T = []; B2.run("crossing", s, B2.FULL, trace=T, **({} if hook is None else dict(hook=hook(s, 1), live=H.Live))); rows += collect([(x["t"], x["q"][:2], x["people"], [(k.position, k.velocity, np.sqrt(np.trace(k.covariance[2:, 2:]) / 2), k.t) for k in x["tracks"]]) for x in T if x["t"] > 6.2])
        if time.time() - t0 > 45: break
    stat(name, rows)
