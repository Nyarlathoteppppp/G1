"""Goals in a door (no room for most headings) for several variants of the navigator."""
import sys, importlib; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/wt_find")
import numpy as np
from t_turn import walk, Room
for name in sys.argv[1:]:
    m = importlib.import_module(name); T, ok = [], []
    for w in (0.80, 0.85):
        room = Room().box(-3, -0.06, -w / 2, 0.06).box(w / 2, -0.06, 3, 0.06)
        for yaw in (0.0, 0.66, 2.84, -0.5, -2.6):
            for seed in range(4):
                t, mode, q = walk(room, (0, -0.05, 1.8), (0.0, 0.0), yaw, 150.0, drift=(0.0, 0.03, 0.02), seed=seed, nav=m.LocalNavigator(m.NavigatorConfig()))
                T.append(t); ok.append(mode == "arrived")
    T, ok = np.array(T), np.array(ok)
    print(f"{name}: arrived {ok.mean():.0%}, time P50 {np.median(T):.0f} P90 {np.percentile(T, 90):.0f} max {T.max():.0f} s; failures end after {np.median(T[~ok]) if (~ok).any() else 0:.0f} s, over 25 s {np.mean(T > 25):.0%}", flush=True)
