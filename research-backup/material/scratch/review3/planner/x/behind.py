"""People on the other side of a low wall, a counter or a glass pane cannot come across, but the planner does not know. The robot walks along y = 0,
the wall is WALL metres to the left, people walk WALL + 0.6 m to the left. behind.py [key=value]"""
import sys, numpy as np
sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review3/planner/x")
import lab as L
args = sys.argv[1:]
def conf():
    c = L.NavigatorConfig()
    for a in args:
        k, v = a.split("="); setattr(c.local, k, float(v))
    return c
for w in (0.7, 0.9):
    hall = L.Hall((-6.0, -1.2, 16.0, 8.0), boxes=[(-6.0, w, 16.0, w + 0.1, 2)]); y = w + 0.1 + 0.5
    S = {"nobody": [], "same way 0.5 m/s beside": [L.line((-0.5, y), (1, 0), 0.5)], "same way 0.5 m/s 1.0 m behind": [L.line((-1.0, y), (1, 0), 0.5, t0=0.8)], "opposite way 1.1 m/s": [L.line((9.0, y), (-1, 0), 1.1)],
         "opposite way 1.1 m/s, five of them": [L.line((6.0 + 3 * k, y), (-1, 0), 1.1) for k in range(5)],
         "comes up to the wall ahead and turns, 1.0 m/s": [L.shuttle((5.0, 6.0), (5.0, y), 1.0)], "two of them come up to it": [L.shuttle((4.0, 6.0), (4.0, y), 1.0), L.shuttle((7.0, y), (7.0, 6.0), 1.0)]}
    for name, people in S.items():
        for seed in (0, 1):
            r = L.go(hall, people, (0.0, 0.0, 0.0), (10.0, 0.0), max_time=65.0, config=conf, seed=seed)
            print(f"wall at {w}: {name:46s} seed {seed} {r['mode']:8s} took {r['took']:5.1f} s path {r['path_m']:5.1f} m stood {r['stood']:4.1f} s aside {r['aside']:4.2f} m static clearance {r['static']:5.2f}", flush=True)
            if not people: break
