"""ClockEstimator alone: a camera at 5 Hz, delays like in the simulation, its clock steps by `d` at 20 s."""
import numpy as np
from realtime.synchronization.clock import ClockEstimator
for d in (5.0, -5.0, 1.0, -1.0, 0.45, 0.3, 0.1, -0.1, -0.3, -0.45):
    rng, c = np.random.default_rng(0), ClockEstimator(30.0, min_transport=0.015)
    e = []
    for t in np.arange(0, 90, 0.2):
        e.append((t, c.update(t + (d if t >= 20 else 0.0), t + max(0.009, rng.normal(0.045, 0.01))) - t))
    e = np.array(e)
    bad = e[(e[:, 0] >= 20) & (abs(e[:, 1]) > 0.05)]
    print(f"step {d:+.2f} s: resets {c.resets}, stamps off by more than 50 ms: {len(bad)}, from {bad[0, 0] if len(bad) else 0:.1f} to {bad[-1, 0] if len(bad) else 0:.1f} s, largest {np.abs(e[e[:, 0] >= 20, 1]).max():.2f} s, at the end {e[-1, 1] * 1e3:.0f} ms")
