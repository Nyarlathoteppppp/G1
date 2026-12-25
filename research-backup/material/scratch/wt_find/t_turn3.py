import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/wt_find")
import corelib; corelib.use(sys.argv[1])
import numpy as np
from t_turn import walk, Room
w, gx, gy, yaw, seed = map(float, sys.argv[2:7])
room = Room().box(-3, w / 2, 0, w / 2 + 0.8).box(-3, -w / 2 - 0.2, 3, -w / 2)
print(walk(room, (-1.0, 0.0, 0.0), (gx, gy), yaw, 150.0, drift=(0.0, 0.03, 0.02), seed=int(seed), verbose=True))
