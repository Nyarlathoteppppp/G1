"""Which returns of a walking person become static obstacles? Planar body, real LocalMap."""
import sys, time, collections
import numpy as np
sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/design/audit")
import bench2 as B2, hybrid as H
from common import D
from realtime.benchmarks import encounters as E_
S_ = [tuple(x) for x in np.load('/tmp/claude-0/s/952302915169/scratchpad/design/audit/starts_crossing.npy')]; E_._starts = lambda scene, n: S_
from realtime import _core; print(_core.__file__)
from realtime.navigation.navigator import Mode
PIL = [(x, y, 0.25) for x in (3.0, 7.0) for y in (3.2, -3.2)]
bins = np.arange(-.1, 2.01, .1); allh, badh = np.zeros(len(bins) - 1), np.zeros(len(bins) - 1)
rows = []; past = collections.deque(maxlen=60)
class Spy(H.Real):
    def __call__(self, t, body, people, hall, eyes, still):
        v = super().__call__(t, body, people, hall, eyes, still)
        P = np.array([w.position() for w in people]); W = self.points; dyn = np.zeros(len(W), bool); dyn[self.local.dynamic_index] = True
        past.append((t, P.copy()))
        tracked = [min((np.linalg.norm(k.position - p) for k in v.tracks if k.hits >= 3), default=9) < .4 for p in P]
        for j, p in enumerate(P):
            if not tracked[j] or np.linalg.norm(p - body.q[:2]) > 4: continue
            on = np.hypot(W[:, 0] - p[0], W[:, 1] - p[1]) < .30; z = W[on, 2]
            allh[:] += np.histogram(z, bins)[0]; badh[:] += np.histogram(z[~dyn[on]], bins)[0]
        s = v.state; jj, ii = np.nonzero(s >= 2); c = np.column_stack([v.grid_origin[0] + (ii + .5) * .05, v.grid_origin[1] + (jj + .5) * .05]); q = body.q[:2]
        d = np.linalg.norm(c - q, axis=1); m = d < 2.5; c, d = c[m], d[m]
        st = (c[:, 0] < -1.8) | (c[:, 0] > 11.8) | (np.abs(c[:, 1]) > 4.8)
        for x, y, r in PIL: st |= np.hypot(c[:, 0] - x, c[:, 1] - y) < r + .12
        c, d = c[~st], d[~st]
        now = np.zeros(len(c), bool); age = np.full(len(c), 9.0)
        for tt, PP in past:
            for p in PP: h = np.hypot(c[:, 0] - p[0], c[:, 1] - p[1]) < .33; age[h] = np.minimum(age[h], t - tt)
        rows.append((t, (age < .05).sum(), ((age >= .05) & (age < 9)).sum(), (age == 9).sum(), d[(age >= .05)].min() if (age >= .05).any() else 9, age[(age < 9)].max() if (age < 9).any() else 0))
        return v
for s in (1010, 1036, 1026):
    past.clear(); t0 = time.time(); n0 = len(rows); h = Spy(s, 1); r = B2.run("crossing", s, B2.FULL, hook=h, live=H.Live); R = np.array(rows[n0:])
    print(s, r["mode"], r["time_s"], r["path_m"], "body", r["body"], round(time.time() - t0, 1), "s | share of scans with cells: under a person %.2f, on the way behind one %.2f, unexplained %.2f; ghosts within 1 m %.2f, oldest %.1f s" % ((R[:, 1] > 0).mean(), (R[:, 2] > 0).mean(), (R[:, 3] > 0).mean(), (R[:, 4] < 1).mean(), R[:, 5].max()))
print("height, returns on tracked walkers, share that is not taken for moving")
for a, n, b in zip(bins, allh, badh): print(f"{a:5.1f} {int(n):7d} {b / max(n, 1):.3f}")
