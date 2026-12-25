import sys, numpy as np
sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/design/audit")
import bench2 as B2, hybrid as H
from types import SimpleNamespace as NS
from realtime.benchmarks import encounters as E
S = [tuple(x) for x in np.load("/tmp/claude-0/s/952302915169/scratchpad/design/audit/starts_crossing.npy")]; E._starts = lambda scene, n: S
hall, people, start, goal = E.scenario("crossing", 1013); h = H.Real(1013, 1); q = np.array([3.0, 0.0, 0.0]); views = []
for n in range(0, 500):
    t = n * .02
    for w in people: w.advance(.02, t, q[:2])
    h.pose(t, q)
    if n >= 40 and n % 5 == 0:
        v = h(t, NS(q=q), people, hall, None, None); views.append((t, v, [(k.t, *np.round(k.position, 3)) for k in v.tracks], int((v.state >= 2).sum())))
for i in (60, 75, 88):
    t, v, then, cells = views[i]; print(f"view of t={t:.2f}: tracks when it was made {then}, the same object read at the end {[(k.t, *np.round(k.position, 3)) for k in v.tracks]}; obstacle cells {cells} -> {int((v.state >= 2).sum())}")
