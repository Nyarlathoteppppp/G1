"""Failures at the end of an aisle with the core given as argument 1; argument 2: number of the case to follow."""
import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/wt_find")
import corelib; corelib.use(sys.argv[1])
import numpy as np
from t_turn import walk, Room
aisle = lambda w: Room().box(-3, w / 2, 0, w / 2 + 0.8).box(-3, -w / 2 - 0.2, 3, -w / 2)
cs = [(w, gx, y, s) for w in (0.8, 0.85, 0.9) for gx in (0.0, 0.25) for y in (1.57, -1.57, 3.1) for s in (1, 2, 3)]
for i, (w, gx, y, s) in enumerate(cs):
    if len(sys.argv) > 2 and i != int(sys.argv[2]): continue
    room = aisle(w); e = room.esdf(); c = []
    t, mode, q = walk(room, (-1.0, 0.0, 0.0), (gx, 0.1), y, 120.0, drift=(0.0, 0.03, 0.02), seed=s, contacts=c, verbose=len(sys.argv) > 2)
    if mode != "arrived" or t > 35 or len(sys.argv) > 2:
        print(f"case {i}: aisle {w} goal ({gx}, 0.1) room {e[int(3.1 / .05), int((gx + 3) / .05)]:.2f} yaw {y} seed {s}: {mode} {t:.0f} s at {np.round(q, 2)} contacts {c[0]}")
