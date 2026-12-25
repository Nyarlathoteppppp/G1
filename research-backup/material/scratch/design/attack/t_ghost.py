"""Ghosts: a cluster that shows up 0.8-3 m from the robot, moves at 1 m/s in any direction for 0.4-0.8 s and is gone, `rate` per second."""
import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/design/attack")
import lab, numpy as np
from lab import Room
def ghosts(rate, speed, where):
    s = {"p": None}
    def f(t, q, rng):
        if s["p"] is not None and t > s["until"]: s["p"] = None
        if s["p"] is None and rng.random() < rate * 0.1:
            r, a, b = rng.uniform(*where), q[2] + rng.uniform(-1.2, 1.2), rng.uniform(-np.pi, np.pi)
            s.update(p=q[:2] + r * np.array([np.cos(a), np.sin(a)]), v=speed * np.array([np.cos(b), np.sin(b)]), t=t, until=t + rng.uniform(0.4, 0.8))
        return [] if s["p"] is None else [(s["p"] + s["v"] * (t - s["t"]), s["v"])]
    return f
def scene(rate, speed, where=(0.8, 3.0)): return dict(hall=Room((-2, -5, 12, 5)), people=[], start=(0, 0, 0), goal=(6, 0), false=ghosts(rate, speed, where))
specs, n, cases = sys.argv[1].split("|"), int(sys.argv[2]), eval(sys.argv[3])
for rate, speed in cases:
    for spec in specs:
        R = [lab.run(scene(rate, speed), spec, seed=k, max_time=60) for k in range(n)]
        print(f"{rate} ghosts/s at {speed} m/s | {spec[:50]:50s} time {np.mean([r['time_s'] for r in R]):5.1f} max {max(r['time_s'] for r in R):5.1f} stood {np.mean([r['stood_s'] for r in R]):4.1f} path {np.mean([r['path_m'] for r in R]):5.2f} jumps/s {np.mean([r['jumps_per_s'] for r in R]):4.2f} ms95 {max(r['ms_p95'] for r in R):4.1f} max {max(r['ms_max'] for r in R):4.1f} {[r['mode'] for r in R if r['mode'] != 'arrived']}", flush=True)
