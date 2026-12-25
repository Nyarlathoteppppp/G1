"""One case of the matrix, with what the navigator does every half second. argv: scene start case t0 t1"""
import sys, numpy as np
from realtime.benchmarks import fault_matrix as m
from realtime.simulation import closed_loop as c
scene, start, name, t0, t1 = sys.argv[1], eval(sys.argv[2]), sys.argv[3], float(sys.argv[4]), float(sys.argv[5])
from realtime.runtime.front import FrontEnd
plan, last = FrontEnd.plan, [0.0]
def traced(self, now, *r, **k):
    out = plan(self, now, *r, **k)
    if out is not None and t0 <= now <= t1 and now - last[0] > 0.49:
        last[0] = now
        sim = SIM[-1]
        T = np.asarray(sim._true_pose(now))
        nav, s = self.last_nav, self.last_safety
        print(f"{now:6.2f} at ({T[0,3]:.2f},{T[1,3]:.2f}) v {np.hypot(*sim.robot.velocity()[:2]):.2f} cmd {np.round(nav.command,2)} {nav.mode.value} '{nav.note}' {s.state.value} {s.reasons} limit {getattr(s,'limit',None)} drift {self.drift_sigma:.2f} path {None if nav.global_path is None else round(float(np.linalg.norm(np.diff(nav.global_path[:, :2], axis=0), axis=1).sum()), 1)} rec {self.nav._recovery is not None} bias {np.round(self.nav.drift.bias, 3) if hasattr(self.nav.drift, 'bias') else ''}", flush=True)
    return out
FrontEnd.plan = traced
SIM = []
init = c.ClosedLoop.__init__
def new(self, *a, **k): SIM.append(self); init(self, *a, **k)
c.ClosedLoop.__init__ = new
case = next(x for x in m.CASES if x.name == name)
r = m.one((scene, case, 0, start, None))
print({k: r[k] for k in ("result", "time_s", "goal_distance_m", "map_error_cm")})
