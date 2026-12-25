"""Goals whose heading the place does not allow: how long until the navigator has arrived or has said that it cannot."""
import sys, importlib; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/wt_find")
import numpy as np
from t_turn import walk, Room
tube = lambda w: Room().box(-3, w / 2, 3, w / 2 + 0.3).box(-3, -w / 2 - 0.3, 3, -w / 2)
aisle = lambda w: Room().box(-3, w / 2, 0, w / 2 + 0.8).box(-3, -w / 2 - 0.2, 3, -w / 2)
sets = {"middle of a long aisle": [(tube(w), (-1.0, 0.0, 0.0), (0.0, 0.0), y) for w in (0.65, 0.7, 0.75) for y in (1.57, -1.2, 2.6)],
        "end of an aisle": [(aisle(w), (-1.0, 0.0, 0.0), (0.0, 0.1), y) for w in (0.8, 0.85, 0.9) for y in (1.57, -1.57, 3.1)]}
for name in sys.argv[1:]:
    m = importlib.import_module(name)
    for what, cs in sets.items():
        T, ok = [], []
        for room, start, goal, yaw in cs:
            for seed in (1, 2, 3):
                t, mode, q = walk(room, start, goal, yaw, 240.0, drift=(0.0, 0.02, 0.0), seed=seed, nav=m.LocalNavigator(m.NavigatorConfig()))
                T.append(t); ok.append(mode)
        T, ok = np.array(T), np.array(ok)
        print(f"{name} {what}: {len(T)} runs, arrived {np.sum(ok == 'arrived')}, gave up {np.sum(ok == 'failed')}, neither after 240 s {np.sum((ok != 'arrived') & (ok != 'failed'))}; time P50 {np.median(T):.0f} P90 {np.percentile(T, 90):.0f} max {T.max():.0f} s", flush=True)
