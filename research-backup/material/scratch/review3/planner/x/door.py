"""A wall across the way at x = 5 with a gap; people cross in front of it or behind it, walk to and fro along it, or stand near. door.py WIDTHS SEEDS [key=value]"""
import sys, numpy as np
sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review3/planner/x")
import lab as L
widths = [float(x) for x in sys.argv[1].split(",")]; seeds = int(sys.argv[2]); args = sys.argv[3:]
def conf():
    c = L.NavigatorConfig()
    for a in args:
        k, v = a.split("="); setattr(c.local, k, float(v))
    return c
for w in widths:
    hall = L.Hall((-6.0, -8.0, 16.0, 8.0), boxes=[(5.0, -8.0, 5.15, -w / 2, 2), (5.0, w / 2, 5.15, 8.0, 2)])
    S = {"nobody": [], "one crosses behind it, meets the robot": [L.line((6.0, -6.0), (0, 1), 1.0, t0=3.6)], "one crosses before it, meets the robot": [L.line((4.2, -6.0), (0, 1), 1.0, t0=2.6)],
         "to and fro behind it, 1.2 m": [L.shuttle((6.2, -2.0), (6.2, 2.0), 0.9)], "to and fro behind it, 2 m": [L.shuttle((7.0, -2.0), (7.0, 2.0), 0.9)], "to and fro before it": [L.shuttle((3.8, -2.0), (3.8, 2.0), 0.9)],
         "two of them behind it": [L.shuttle((6.4, -2.5), (6.4, 2.5), 0.9), L.shuttle((7.4, 2.5), (7.4, -2.5), 1.0)],
         "follows through the gap at 0.45 m/s, 1.5 m behind": [L.line((-1.5, 0.0), (1, 0), 0.45, t0=0.8)]}
    for name, people in S.items():
        for seed in range(seeds):
            r = L.go(hall, people, (0.0, 0.0, 0.0), (10.0, 0.0), max_time=70.0, config=conf, seed=seed)
            print(f"gap {w}: {name:50s} seed {seed} {r['mode']:8s} took {r['took']:5.1f} s path {r['path_m']:5.1f} m stood {r['stood']:4.1f} s static {r['static']:6.3f} person {r['gap_m']:5.2f} contacts {len(r['contacts'])}", flush=True)
            if not people: break
