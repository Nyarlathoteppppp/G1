"""Last turns next to and in narrow places, robot with drift and sway. Argument 1: core to use."""
import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/wt_find")
import corelib; corelib.use(sys.argv[1])
import numpy as np
from t_turn import walk, Room
def show(name, room, start, goal, yaws, T=150.0):
    out = []
    for yaw in yaws:
        for seed in (1, 2, 3):
            n = []; t, mode, q = walk(room, start, goal, yaw, T, drift=(0.0, 0.03, 0.02), seed=seed, contacts=n)
            out.append(f"{mode[:4]} {t:.0f}" + (f" ({n[0]} contacts)" if n[0] else ""))
    print(f"{name}: {', '.join(out)}")
door = lambda w: Room().box(-3, -0.06, -w / 2, 0.06).box(w / 2, -0.06, 3, 0.06)
for w in (0.80, 0.85, 0.90):
    show(f"in a door of {w} m, heading 0 / 0.66 / 2.84", door(w), (0, -0.05, 1.8), (0, 0.0), (0.0, 0.66, 2.84))
aisle = lambda w: Room().box(-3, w / 2, 0, w / 2 + 0.8).box(-3, -w / 2 - 0.2, 3, -w / 2)      # wall below, table above up to x = 0
for w in (0.80, 0.85, 0.90):
    for gx in (0.0, 0.25, 0.4):
        room = aisle(w); e = room.esdf(); gy = 0.3 if gx > 0.3 else 0.1
        i = int((gx + 3) / 0.05), int((gy + 3) / 0.05)
        show(f"end of an aisle of {w} m, goal ({gx},{gy}) with {e[i[1], i[0]]:.2f} m of room, heading 1.57 / -1.57 / 3.1", room, (-1.0, 0.0, 0.0), (gx, gy), (1.57, -1.57, 3.1))
