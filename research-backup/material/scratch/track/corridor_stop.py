"""Why does the robot stop in the blank corridor? python corridor_stop.py SEED X Y YAW"""
import sys
from realtime.simulation.closed_loop import ClosedLoop, RunConfig
from realtime.simulation.world import SCENES
seed, start = int(sys.argv[1]), tuple(float(v) for v in sys.argv[2:5])
w = SCENES["corridor"](); w.start = start
sim = ClosedLoop(w, RunConfig(seed, 60.0, progress=False)); last = [None]
front = sim.core.front; inner = front.guard if hasattr(front, "guard") else None
step = sim.core.guard
def guard(now, *a, **k):
    out = step(now, *a, **k); s = sim.core.last_safety; now_ = (s.state, tuple(s.reasons))
    if now_ != last[0]:
        last[0] = now_; print(round(now, 2), s.state, list(s.reasons), "sigma", round(float(sim.core.drift_sigma), 3), flush=True)
    return out
sim.core.guard = guard
r = sim.run(); print({k: r[k] for k in ("mode", "time_s", "path_m", "goal_distance_m")})
