"""Narrow places, corrected creep model: arrivals, time and contacts with the core given as argument 1."""
import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/wt_find")
import corelib; corelib.use(sys.argv[1])
import numpy as np
from t_turn import walk, Room
door = lambda w: Room().box(-3, -0.06, -w / 2, 0.06).box(w / 2, -0.06, 3, 0.06)
aisle = lambda w: Room().box(-3, w / 2, 0, w / 2 + 0.8).box(-3, -w / 2 - 0.2, 3, -w / 2)
corner = Room().box(-1.4, 0, 0, 0.8).box(-3, -1.0, 3, -0.84)
sets = {"goal in a door": [(door(w), (0, -0.05, 1.8), (0, 0), y) for w in (0.8, 0.85) for y in (0.0, 0.66, 2.84, -0.5)],
        "goal at the end of an aisle": [(aisle(w), (-1.0, 0.0, 0.0), (gx, 0.1), y) for w in (0.8, 0.85, 0.9) for gx in (0.0, 0.25) for y in (1.57, -1.57, 3.1)],
        "start with the hands at a table corner": [(corner, (x, y, a), (-2.2, -0.42), None) for x, y in ((0.20, -0.22), (0.23, -0.19), (0.17, -0.25)) for a in (2.3, 2.56, 2.8)]}
for name, cs in sets.items():
    T, ok, C = [], [], []
    for room, start, goal, yaw in cs:
        for seed in (1, 2, 3):
            c = []; t, mode, q = walk(room, start, goal, yaw, 120.0, drift=(0.0, 0.03, 0.02), seed=seed, contacts=c)
            T.append(t); ok.append(mode == "arrived"); C.append(c[0])
    T, C = np.array(T), np.array(C)
    print(f"  {name}: {len(T)} runs, arrived {np.mean(ok):.0%}, time P50 {np.median(T):.0f} P90 {np.percentile(T, 90):.0f} max {T.max():.0f} s, periods with contact {C.sum()} in {np.mean(C > 0):.0%} of the runs", flush=True)
