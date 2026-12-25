"""False sightings: a cluster that shows up 0.8-3 m from the robot for 0.3-0.6 s and hops about by `hop` metres (1 sigma) per scan, `rate` per second."""
import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/design/attack")
import lab, scenes as S, numpy as np
from lab import Room
def ghosts(rate, hop, where):
    state = {"p": None, "until": 0}
    def f(t, q, rng):
        if state["p"] is None or t > state["until"]:
            state["p"] = None
            if rng.random() < rate * 0.1:
                r, a = rng.uniform(*where), q[2] + rng.uniform(-1.2, 1.2)
                state["p"], state["until"] = q[:2] + r * np.array([np.cos(a), np.sin(a)]), t + rng.uniform(0.3, 0.6)
        return [] if state["p"] is None else [(state["p"] + rng.normal(0, hop, 2), np.zeros(2))]
    return f
def scene(rate, hop, where=(0.8, 3.0)): return dict(hall=Room((-2, -5, 14, 5)), people=[], start=(0, 0, 0), goal=(10, 0), false=ghosts(rate, hop, where))
specs, n = sys.argv[1].split("|"), int(sys.argv[2])
for rate, hop in ((0.0, 0.0), (0.3, 0.1), (1.0, 0.1), (0.3, 0.2)):
    for spec in specs:
        R = [lab.run(scene(rate, hop), spec, seed=k, max_time=60) for k in range(n)]
        print(f"{rate} ghosts/s hopping {hop} m | {spec[:50]:50s} time {np.mean([r['time_s'] for r in R]):5.1f} max {max(r['time_s'] for r in R):5.1f} stood {np.mean([r['stood_s'] for r in R]):4.1f} path {np.mean([r['path_m'] for r in R]):5.2f} jumps/s {np.mean([r['jumps_per_s'] for r in R]):4.2f} ms95 {max(r['ms_p95'] for r in R):4.1f} max {max(r['ms_max'] for r in R):4.1f} {[r['mode'] for r in R if r['mode'] != 'arrived']}", flush=True)
