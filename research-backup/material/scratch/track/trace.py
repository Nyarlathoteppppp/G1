"""What the safety gate released and what the robot did while its commands were lost.   trace.py SCENE KIND DURATION SEED_INDEX [END]"""
import sys, numpy as np
from realtime.benchmarks.fault_matrix import poses, BEGIN
from realtime.simulation.closed_loop import ClosedLoop, Fault, RunConfig
from realtime.simulation.world import SCENES
scene, kind, d, k = sys.argv[1], sys.argv[2], float(sys.argv[3]), int(sys.argv[4]); end = float(sys.argv[5]) if len(sys.argv) > 5 else BEGIN + d + 3
w = SCENES[scene](); w.start = poses(scene, k + 1)[k]
sim = ClosedLoop(w, RunConfig(k, end, faults=() if kind == 'none' else (Fault(kind, BEGIN, d),)))
rows, guard = [], sim.core.front.guard
def watched(now, **e):
    s = guard(now, **e); f = sim.core.front
    v = np.zeros(3) if f.last_scan is None or f.lio.state_at(now) is None else f._levelled(f.lio.state_at(now))[1]
    rows.append((now, s.state.value, *s.command, *v, "" if f.last_nav is None else f.last_nav.note, " ".join(s.reasons))); return s
sim.core.front.guard = watched
r = sim.run(); print({k: r[k] for k in ("mode", "time_s", "path_m")}, sim.core.safety.events)
for q in rows[::5]:
    if kind != 'none' and BEGIN - 0.5 <= q[0] <= end:
        v = np.hypot(q[2], q[3]); a = (q[5] * q[2] + q[6] * q[3]) / v if v > 1e-6 else 0.0
        print(f"{q[0]:6.2f} {q[1]:7s} cmd {q[2]:5.2f} {q[3]:5.2f} {q[4]:5.2f} |v| {v:4.2f} along {a:5.2f}  {q[8]:20s} {q[9]}")
np.save(sys.argv[0].replace("trace.py", f"{scene}_{kind}_{d}_{k}.npy"), np.array([[q[0], q[1] == "active", *q[2:8]] for q in rows], float))
