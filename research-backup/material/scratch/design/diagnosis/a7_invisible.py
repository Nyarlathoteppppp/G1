"""After somebody turned round: for how many planning calls is he missing from the planner's list of moving people (hits >= 2 and |v| > 0.21)?
Also: what the planner is told about his velocity along his way, against the truth."""
import numpy as np
from common import RUNS, load
for seed, (tc, who) in RUNS.items():
    d = load(seed); C = d["calls"]; rows = []
    prev = None
    for c in C:
        t = c["t"]
        if not (tc - 4.4 < t < tc + 0.05): prev = c; continue
        p, v = np.asarray(c["walkers"][who][0])[:2], np.asarray(c["walkers"][who][1])[:2]
        near = [m for m in c["moving"] if np.linalg.norm(np.asarray(m[0])[:2] - p) < 0.6]
        rows.append((t, v[1], near[0][1][1] if near else np.nan, near[0][3] if near else np.nan, c["command"][0], c["limit"], np.linalg.norm(p - c["true"][:2])))
    turn = [r[0] for a, r in zip(rows, rows[1:]) if np.sign(a[1]) != np.sign(r[1])]
    miss = [r for r in rows if np.isnan(r[2])]
    print(f"{seed}: contact {tc}; true velocity changes sign or starts at {[round(x,2) for x in turn]}")
    print("   not in the planner's list at", [f"{r[0]:.2f} (dist {r[6]:.2f} m, cmd vx {r[4]:.2f})" for r in miss])
    if turn:
        t0 = turn[-1] if turn[-1] < tc - 1 else turn[0]
        print("   t after the turn: told/true velocity, sigma, cmd vx:", " | ".join(f"{r[0]-t0:+.1f}: {r[2]:.2f}/{r[1]:.1f} s{r[3]:.2f} {r[4]:.2f}" for r in rows if -0.15 < r[0] - t0 < 1.3))
