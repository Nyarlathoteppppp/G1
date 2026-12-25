"""Same step sizes for a camera with 30 pictures per second."""
import numpy as np
from realtime.synchronization.clock import ClockEstimator
for d in (-0.05, -0.1, -0.13, -0.2, -0.3, -0.45):
    rng, c, e = np.random.default_rng(0), ClockEstimator(30.0, min_transport=0.015), []
    for t in np.arange(0, 120, 1 / 30):
        e.append((t, c.update(t + (d if t >= 20 else 0.0), t + max(0.009, rng.normal(0.045, 0.01))) - t))
    e = np.array(e); bad = e[(e[:, 0] >= 20) & (abs(e[:, 1]) > 0.5 * abs(d))]
    print(f"step {d:+.2f} s: resets {c.resets}, wrong by more than half of it until {bad[-1, 0] - 20 if len(bad) else 0:.1f} s after the step")
