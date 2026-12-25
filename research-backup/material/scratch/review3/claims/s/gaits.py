"""What the planner takes for the walk of somebody before he slowed down, for turns of different duration (true velocities, ten times a second, no noise)."""
import numpy as np
from types import SimpleNamespace as NS
from realtime.navigation.navigator import Gaits
from realtime.benchmarks import encounters as E
for T in (0.5, 1.0, 1.5, 2.0):
    for v0 in (0.8, 1.0, 1.2):
        E.TURN = T; g = Gaits(); out = []
        for n in range(60):
            t = 0.1 * n; v = v0 * E.turned(t - 2.0)[1]
            out.append((t - 2.0, v, g.update([NS(id=1, t=t, velocity=np.array([0.0, v]))])[0][1]))
        o = np.array(out); half = o[np.argmin(np.abs(o[:, 0] - T / 2))]
        done = lambda r: 0.5 - 0.5 * np.clip(r[1] * r[2] / max(r[2] ** 2, 1e-9), -1, 1) if abs(r[2]) > 0.3 else 0.0
        q = o[np.argmin(np.abs(o[:, 0] - T / 4))]
        print(f"turn {T} s, walked {v0} m/s: a quarter through the turn speed {q[1]:5.2f} remembered {q[2]:5.2f} -> planner says {done(q):.2f} done (truth 0.25) | half-way speed {half[1]:5.2f} remembered {half[2]:5.2f} -> {done(half):.2f} (truth 0.50)")
