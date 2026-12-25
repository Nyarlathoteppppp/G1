"""How long after somebody sets off (walker_0 at 4.5 s, walker_2 at 11.0 s) or turns round does the planner know of him, and does it see him at all?"""
import numpy as np
from common import RUNS, load
for seed in RUNS:
    d = load(seed); C = d["calls"]
    for who, start in ((0, 4.5), (2, 11.0)):
        first = None; line = []
        for c in C:
            t = c["t"]
            if not (start - 0.05 <= t < start + 3.2): continue
            p = np.asarray(c["walkers"][who][0])[:2]; q = c["true"]
            near = [m for m in c["moving"] if np.linalg.norm(np.asarray(m[0])[:2] - p) < 0.6]
            # line of sight past the pillars
            hid = 0
            for x, y in ((3.0, 3.2), (3.0, -3.2), (7.0, 3.2), (7.0, -3.2)):
                a, b = q[:2], p; ab = b - a; u = np.clip(((x, y) - a) @ ab / (ab @ ab), 0, 1); hid = max(hid, 0.25 - np.linalg.norm(a + u * ab - (x, y)))
            if near and first is None: first = (round(t - start, 2), round(float(np.linalg.norm(p - q[:2])), 2))
            line.append(f"{t-start:.1f}:{'-' if not near else f'{near[0][1][1]:.2f}'}{'h' if hid > 0 else ''}")
        print(seed, f"walker_{who}: sets off {start}; first known after {first} (s, distance m)   (h: hidden by a pillar)"); print("     ", " ".join(line[::2]))
