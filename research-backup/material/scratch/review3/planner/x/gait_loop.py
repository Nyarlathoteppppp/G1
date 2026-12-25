"""Somebody passes ahead of the walking robot, turns round within T s and comes back (grid of scan8.py). The tracker is the filter of the bench instead of
the true velocity 0.15 s ago. gait_loop.py T RULE   RULE: now | peak | none"""
import sys, time, numpy as np
sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review3/planner/x")
import lab as L
from realtime.navigation import navigator as N
T, rule = float(sys.argv[1]), sys.argv[2]
if rule == "peak": N.Gaits = L.Peak
def conf():
    c = L.NavigatorConfig()
    if rule == "none": c.local.p_turn = 0.0
    return c
hall = L.Hall((-4.0, -8.0, 9.0, 8.0))
def person(d, v, k, before):
    """is `d` metres before the crossing when the robot, which walks from x=0 on, is `before` metres before the line at x = 2.0"""
    meet = 0.6 + 0.9 + (2.0 - before) / 0.5             # about when the robot is there (gate, start)
    tb = (d / v) + k                                     # turns k seconds after passing the crossing
    def f(t):
        s = t - meet
        if s <= tb: y = v * s - d
        elif s - tb < T: y = v * tb - d + v * ((s - tb) - (s - tb) ** 2 / T)
        else: y = v * tb - d + v * (T - (s - tb))
        return np.array([2.0, y])
    return L.Way(f)
low = {}; t0 = time.time()
J = [(d, v, k) for d in (0.8, 1.1, 1.4) for v in (0.8, 1.0, 1.2) for k in (1.0, 1.4, 1.8, 2.2)]
for d, v, k in J:
    r = L.go(hall, [person(d, v, k, 0.8)], (0.0, 0.0, 0.0), (6.0, 0.0), seed=int(10 * d + 100 * v), config=conf, max_time=L.BEGIN + 14.0)
    low[d, v, k] = r["gap_m"], r["took"]
g = np.array([x[0] for x in low.values()])
for d in (0.8, 1.1, 1.4):
    for v in (0.8, 1.0, 1.2): print(f"distance {d} speed {v}: " + " ".join("%6.2f" % low[d, v, k][0] for k in (1.0, 1.4, 1.8, 2.2)))
print(f"turn {T} s rule {rule}: contacts {(g < 0).sum()} deeper than 5 cm {(g < -0.05).sum()} closer than 10 cm {(g < 0.1).sum()} of {len(g)}, {time.time() - t0:.0f} s")
