"""grid3.py VARIANT TURN K0 K1 DK [NOISE]: grid2.py, but the planner gets the velocity from the tracking filter of the planar bench (positions every 0.1 s),
not the true velocity of 0.15 s ago as in the tests."""
import sys
sys.argv, args = sys.argv[:6], sys.argv[1:]
import numpy as np
import realtime.tests.test_people as T
from realtime.benchmarks import encounters as E
noise = float(args[5]) if len(args) > 5 else 0.0
real_meeting = T.meeting; box = {}
def meeting(*a, **k):
    box["eyes"] = E.Eyes(np.random.default_rng(1), [], noise); return real_meeting(*a, **k)
def track(p, v, t, walks=True, sigma=0.17):
    e = box["eyes"]; p, v = np.array(p, float), np.array(v, float)
    if not e.tracks:                                             # he has been in sight for a while already
        for j in range(20, 0, -1): e.look(t - 0.1 * j, np.array([1e3, 1e3]), [(p - 0.1 * j * v, v)])
    e.look(t, np.array([1e3, 1e3]), [(np.array(p, float), np.array(v, float))])
    c = [k for k in e.copy() if k.hits >= 1]
    if not c: return T0(p, v, t, walks, sigma)
    k = min(c, key=lambda k: np.linalg.norm(k.position - p)); k.id = 1; return k
T0 = T.track; T.meeting = meeting; T.track = track
print("velocities from the filter, noise", noise, end=": ")
exec(open("/tmp/claude-0/s/952302915169/scratchpad/review3/claims/s/grid2.py").read())
