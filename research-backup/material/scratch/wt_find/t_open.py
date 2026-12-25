"""An empty room, a robot that creeps sideways while it steps: time until it has arrived, by variant."""
import sys, importlib; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/wt_find")
import numpy as np
from t_turn import walk, Room
room = Room(); res = {}
for name in sys.argv[1:]:
    m = importlib.import_module(name); rows = []
    for d in ((0, 0, 0), (0, 0.03, 0), (0, -0.04, 0), (-0.03, 0.03, 0)):
        for start in ((-1.0, 0, 0), (0.0, 0.32, 0), (0.28, 0.0, 0.0), (0.31, 0.0, 0.0), (-0.29, 0.0, 3.0), (0.0, -0.35, 1.0)):
            for yaw in (0.0, 1.5, -1.5, 3.0):
                t, mode, q = walk(room, start, (0.0, 0.0), yaw, 60.0, drift=d, nav=m.LocalNavigator(m.NavigatorConfig()))
                rows.append((t, d, start, yaw, mode, np.round(q, 2).tolist()))
    T = np.array([r[0] for r in rows]); res[name] = T
    print(f"{name}: {len(T)} cases, arrived {np.mean([r[4] == 'arrived' for r in rows]):.0%}, mean {T.mean():.1f} s, P90 {np.percentile(T, 90):.1f}, max {T.max():.1f} s, over 15 s {np.sum(T > 15)}")
    for r in sorted(rows, key=lambda r: -r[0])[:4]: print("    ", r)
