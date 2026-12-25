"""HostClock of the DDS adapter (IMU 200 Hz): the clock of the robot is set back by 0.5 s at 40 s. How old does the data look afterwards?"""
import numpy as np
from realtime.g1_adapter.dds_source import HostClock
for step in (-0.5, 0.5):
    rng, c, out = np.random.default_rng(0), HostClock(), []
    for t in np.arange(0, 180, 0.005):
        a = t + 0.002 + rng.exponential(0.001)
        h = c.update(500 + t + (step if t >= 40 else 0.0), a)
        out.append((t, np.nan if h is None else a - h))
    out = np.array(out)
    bad = out[(out[:, 0] >= 40) & ~(np.abs(out[:, 1]) < 0.1)]
    print(f"step {step:+.1f} s: no stamp, or data that looks older than 0.1 s, from {bad[0, 0]:.1f} to {bad[-1, 0]:.1f} s, resets {c.resets}")
