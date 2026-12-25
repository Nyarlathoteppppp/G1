import sys, numpy as np
sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review3/planner/x")
import lab as L
from realtime import _core
from realtime.navigation import navigator as N
w = 0.8; hall = L.Hall((-6.0, -8.0, 16.0, 8.0), boxes=[(5.0, -8.0, 5.15, -w / 2, 2), (5.0, w / 2, 5.15, 8.0, 2)])
calls = []
class Core:
    def __getattr__(self, n):
        if n != "plan_local": return getattr(_core, n)
        def spy(*a, **k):
            r = _core.plan_local(*a, **k); calls.append((a, k, np.array(r.command))); return r
        return spy
N._core = Core()
r = L.go(hall, [L.line((-1.5, 0.0), (1, 0), 0.45, t0=0.8)], (0.0, 0.0, 0.0), (10.0, 0.0), max_time=L.BEGIN + float(sys.argv[1]), seed=0)
a, k, cmd = calls[-1]
grid, pose, vel, field, moving, ref, limit, dist, head, conf, age, told, decided, dfor = a
print("pose", np.round(pose, 2), "vel", np.round(vel, 2), "people", len(moving), "limit", limit, "distance", dist, "told", told, "decided", decided, dfor, "cmd", cmd, "creep", conf.creep)
f = np.asarray(field); o = hall
st = None
import realtime.navigation.navigator as NN
conf.explain = True; res = _core.plan_local(*a, **k); conf.explain = False
t = res.table; order = np.argsort(t[:, 3])
print("candidates", res.candidates, "admissible", res.admissible)
print("vx vy wz score goal heading clear miss minclear risk dyn trapped")
for i in order[:8]: print(np.round(t[i], 3))
g = np.where((t[:, 0] > 0.3))[0]; g = g[np.argsort(t[g, 3])][:5]
print("best that walk"); [print(np.round(t[i], 3)) for i in g]
last = r["trace"][-1]["out"]; path = last.global_path
print("route", None if path is None else (len(path), np.round(path[0], 2), np.round(path[len(path) // 2], 2), np.round(path[-1], 2)))
# value of the cost to go around the robot
origin = None
print("field at robot rows: finite share", np.isfinite(f).mean(), f.shape)
np.save("/tmp/claude-0/s/952302915169/scratchpad/review3/planner/x/field.npy", f)
