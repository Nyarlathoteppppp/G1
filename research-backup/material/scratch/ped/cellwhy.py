"""Why did the planner choose this? For one meeting of grid.py: per planning call the chosen command, its terms, and the candidate with the smallest trapped share."""
import sys, importlib.util
import numpy as np
from realtime import _core
spec = importlib.util.spec_from_file_location("grid", "/tmp/claude-0/s/952302915169/scratchpad/ped/grid.py"); g = importlib.util.module_from_spec(spec); spec.loader.exec_module(g)
import realtime.navigation.navigator as N
rows = []
real = _core.plan_local
def spy(*a, **k):
    r = real(*a, **k)
    rows.append((r.table.copy(), np.array(r.command), r.time_to_contact))
    return r
x, d, v = map(float, sys.argv[1:4]); extra = sys.argv[4] if len(sys.argv) > 4 else ""
class Core:
    def __getattr__(self, n): return spy if n == "plan_local" else getattr(_core, n)
N._core = Core()
tr = []
print("result", g.closed(x, d, v, g.settings(extra + ",explain:1"), trace=tr))
print("columns: vx vy wz | score goal head clear miss | risk dyn trapped"); T = tr
for i, ((t, c, ttc), s) in enumerate(zip(rows, T)):
    j = int(np.argmin(np.abs(t[:, :3] - c).sum(1) + 1e-3 * t[:, 3])); k = int(np.argmin(t[:, 11] + 1e-4 * t[:, 3])); m = int(np.argmin(np.where((t[:, :3] == 0).all(1), 0, 1)))
    f = lambda r: "%5.2f %5.2f %5.2f | %6.2f %5.2f %4.2f %4.2f %4.2f | %4.2f %4.2f %4.2f" % (*r[:4], *r[4:8], *r[9:12])
    print("%4.1f x %5.2f y %5.2f yaw %4.2f person %5.2f gap %5.2f  CHOSEN %s   LEAST %s" % (s[0], s[1], s[2], s[3], s[10], s[11], f(t[j]), f(t[k])))
