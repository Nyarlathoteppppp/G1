import sys
import numpy as np
from common import *
for seed, (tc, who) in RUNS.items():
    d = load(seed); t, P = people(d); C = d["calls"]
    q = np.array([c["true"] for c in C]); v = np.array([c["vtrue"] for c in C])
    g = hull_gap(q, P[:, who])
    k = int(np.argmin(np.abs(t - tc)))
    has = [c["table"] is not None and len(c["table"]) for c in C]
    first = next((c["t"] for c, h in zip(C, has) if h), None)
    print(f"{seed}: calls {len(C)} from {t[0]:.2f} to {t[-1]:.2f}, tables from {first}; contact {tc}; hull gap at contact {g[k]:.3f} at {t[k]:.2f}; min gap {np.nanmin(g):.3f}")
    print("   keys", list(C[-1].keys()), "footprint", )
