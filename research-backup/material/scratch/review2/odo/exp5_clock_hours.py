import sys, time
from pathlib import Path
sys.path.insert(0, str(Path(__file__).parent))
import numpy as np
from exp3_clock import new, old
rng = np.random.default_rng(0)
for rate, hours in ((30, 10), (200, 2)):
    n = int(rate * hours * 3600)
    c = new()
    t = np.arange(n) / rate
    # crystal: 30 ppm +- 5 ppm with the temperature over an hour
    drift = 30e-6 * t + 5e-6 * 3600 / (2 * np.pi) * np.sin(2 * np.pi * t / 3600)
    stamp, arrival = 1.7e9 + t + drift, 5000 + t + 0.004 + rng.exponential(0.004, n)
    worst, last, back, size = 0, None, 0, 0
    for i in range(n):
        h = c.update(stamp[i], arrival[i])
        if i > 1000:
            worst = max(worst, abs(h - 5000 - t[i] - 0.004)); back += h <= last
            size = max(size, len(c._hull), len(c._young))
        last = h
    print(rate, "Hz", hours, "h: worst error ms", round(worst * 1e3, 3), "going back", back, "largest hull", size, "resets", c.resets)
