"""why_slow.py SCENE SEED SPEC FROM TO EVERY: planar run with settings, one line per second: pose, command, terms of the chosen command, people"""
import sys, importlib.util
import numpy as np
from realtime import _core
from realtime.benchmarks import encounters as E
import realtime.navigation.navigator as N
spec = importlib.util.spec_from_file_location("v", "/tmp/claude-0/s/952302915169/scratchpad/ped/variants.py"); V = importlib.util.module_from_spec(spec); spec.loader.exec_module(V)
rows = []
class Core:
    def __getattr__(self, n):
        if n != "plan_local": return getattr(_core, n)
        def spy(*a, **k):
            r = _core.plan_local(*a, **k); rows.append((r.table.copy(), np.array(r.command), a[6])); return r
        return spy
N._core = Core()
scene, seed, s, lo, hi, every = sys.argv[1], int(sys.argv[2]), sys.argv[3], float(sys.argv[4]), float(sys.argv[5]), int(sys.argv[6])
tr, idx = [], []
class T(list):
    def append(self, x): idx.append(len(rows) - 1); super().append(x)
tr = T(); r = E.run(scene, seed, V.make(s + ",explain:1"), max_time=hi + 0.2, trace=tr)
print({k: r[k] for k in ("mode", "time_s", "contacts", "gap_m")})
for c, i in list(zip(tr, idx))[::every]:
    if not lo <= c["t"] <= hi: continue
    q, o = c["q"], c["out"]; pe = " ".join(f"({p[0]-q[0]:5.1f},{p[1]-q[1]:5.1f} v {v[0]:4.1f},{v[1]:4.1f})" for p, v in c["people"] if np.linalg.norm(p - q[:2]) < 5)
    line = f"{c['t']:5.1f} q {q[0]:5.2f} {q[1]:5.2f} {q[2]:5.2f} cmd {o.command[0]:5.2f} {o.command[1]:5.2f} {o.command[2]:5.2f} {o.mode.value:8s} {o.note[:22]:22s}"
    if i >= 0:
        t, cmd, lim = rows[i]; j = int(np.argmin(np.abs(t[:, :3] - cmd).sum(1))); g = int(np.argmin(np.where(t[:, 0] > 0.45, t[:, 3], 1e9)))
        f = lambda r: "%5.2f %5.2f %5.2f s %5.2f goal %5.2f clr %4.2f risk %4.2f dyn %4.2f trap %4.2f" % (*r[:4], r[4], r[6], r[9], r[10], r[11])
        line += f" lim {lim:4.2f} | {f(t[j])} | go: {f(t[g])}"
    print(line, "|", pe)
