"""What the local map of the full simulation shows that is not there: obstacle cells that belong to nothing static."""
import sys
sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/design/audit"); from common import *
from realtime.geometry import inv, transform
PIL = [(x, y, 0.25) for x in (3.0, 7.0) for y in (3.2, -3.2)]
files = sys.argv[1:] or sorted(glob.glob(A + "rec/*.pkl"))
tot = {}
for f in files:
    o = full(f); G = o.d["T_true_odom"]; rows = []
    for i, c in enumerate(o.d["calls"]):
        if o.t[i] < 6.2: continue
        s = c["state"]; jj, ii = np.nonzero(s >= 2); ju, iu = np.nonzero(s == 0)
        w = lambda a, b: transform(G, np.column_stack([c["origin"][0] + (b + .5) * .05, c["origin"][1] + (a + .5) * .05, np.zeros(len(a))]))[:, :2]
        p, u = w(jj, ii), w(ju, iu); q = o.q[i, :2]
        static = (np.abs(p[:, 0] + 2) < .2) | (np.abs(p[:, 0] - 12) < .2) | (np.abs(p[:, 1] + 5) < .2) | (np.abs(p[:, 1] - 5) < .2) | (p[:, 0] < -2) | (p[:, 0] > 12) | (np.abs(p[:, 1]) > 5)
        for x, y, r in PIL: static |= np.hypot(p[:, 0] - x, p[:, 1] - y) < r + .12
        d = np.linalg.norm(p - q, axis=1); dw = np.min(np.linalg.norm(p[:, None] - o.P[i][None], axis=2), 1) if len(p) else np.zeros(0)
        g = ~static & (d < 2.0)
        inside = (u[:, 0] > -1.8) & (u[:, 0] < 11.8) & (np.abs(u[:, 1]) < 4.8)
        for x, y, r in PIL: inside &= np.hypot(u[:, 0] - x, u[:, 1] - y) > r + .15
        du = np.linalg.norm(u - q, axis=1)
        rows.append((o.t[i], (g & (dw < .35)).sum(), (g & (dw >= .35)).sum(), d[g].min() if g.any() else 9, (inside & (du < 1.5)).sum(), du[inside].min() if inside.any() else 9))
    R = np.array(rows)
    print(o.seed, "share of calls with cells where a person is now %.2f, ghosts elsewhere %.2f, ghosts within 1 m %.2f | unknown cells within 1.5 m: share %.2f median count %.0f nearest %.2f" % ((R[:, 1] > 0).mean(), (R[:, 2] > 0).mean(), (R[:, 3] < 1).mean(), (R[:, 4] > 0).mean(), np.median(R[:, 4]), np.min(R[:, 5])))
    tot[o.seed] = R
np.save(A + "ghosts.npy", tot, allow_pickle=True)
