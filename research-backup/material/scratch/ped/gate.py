"""gate.py SCENE SEED FROM TO: command of the planner, what the safety gate let through, and what the body did"""
import sys
import numpy as np
from realtime.benchmarks import encounters as E
from realtime.safety.supervisor import SafetySupervisor
log = []
real = SafetySupervisor.step
def step(self, x):
    r = real(self, x); log.append((x.now, np.array(x.command).copy(), np.array(r.command).copy(), r.state.value, list(r.reasons), np.array(x.velocity).copy(), None if x.points_body is None else x.points_body.copy())); return r
SafetySupervisor.step = step
E.run(sys.argv[1], int(sys.argv[2]), max_time=float(sys.argv[4]) + 0.1)
for t, c, g, st, why, v, p in log[::5]:
    if float(sys.argv[3]) <= t <= float(sys.argv[4]):
        q = p[np.argsort(np.hypot(p[:, 0], p[:, 1]))[:1]] if p is not None and len(p) else np.zeros((1, 3))
        print(f"{t:6.2f} asked {c.round(2)} let through {g.round(2)} {st} {why} | body {v.round(2)} | nearest point ahead {q[0, 0]:.2f} side {q[0, 1]:.2f}")
