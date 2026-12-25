import sys, numpy as np
from realtime.sensors.grandtour import GrandTourMission
m = GrandTourMission("/home/user/data/grandtour/2024-11-11-16-14-23")
t, p = [np.asarray(x) for x in (m.prism() if callable(getattr(m, "prism", None)) else (m.prism_t, m.prism_p))][:2]
print(len(t), t[-1] - t[0], "gaps over 1 s:", [(round(float(a), 1), round(float(d), 1)) for a, d in zip(t[:-1] - t[0], np.diff(t)) if d > 1.0][:20])
print("sum", np.linalg.norm(np.diff(p, axis=0), axis=1).sum())
