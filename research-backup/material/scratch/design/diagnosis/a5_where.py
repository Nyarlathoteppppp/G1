"""Where was the robot, and what limited its speed: blind edges by pillars or people?"""
import numpy as np
from common import *
for seed, (tc, who) in RUNS.items():
    d = load(seed); C = d["calls"]
    print(f"== {seed} start {np.round(d['start'],2)}")
    for c in C:
        if c["t"] < tc - 3.4 or c["t"] > tc + 0.05 or int(round(c["t"] * 10)) % 3: continue
        p = c["true"]
        pil = [(x, y) for x in (3.0, 7.0) for y in (3.2, -3.2)]
        dp = [np.hypot(p[0] - x, p[1] - y) for x, y in pil]
        print(f"  {c['t']:.2f} robot {p[0]:.2f} {p[1]:.2f} yaw {p[2]:.2f} nearest pillar {min(dp):.2f} limit {c['limit']:.2f} | " + " ".join(f"w{k} {np.linalg.norm(w[0]-p[:2]):.2f} m" for k, w in enumerate(c["walkers"])))
