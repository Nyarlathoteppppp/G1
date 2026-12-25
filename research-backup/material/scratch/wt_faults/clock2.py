"""Accuracy of the estimator without steps: 10 min, two rates, drifts, delays with a long tail. Prints errors after the first 60 s [ms]."""
import sys, time, numpy as np
from realtime.synchronization.clock import ClockEstimator
for rate in (10, 200):
    for ppm in (0, 50, -50):
        rng, c, e = np.random.default_rng(1), ClockEstimator(30.0), []
        t0 = time.perf_counter()
        for t in np.arange(0, 600 if rate == 10 else 200, 1 / rate):
            delay = 0.004 + rng.lognormal(np.log(0.004), 0.9)
            e.append(c.update(1000 + t * (1 + ppm * 1e-6), t + delay) - t - 0.004)
        dt = (time.perf_counter() - t0) / len(e) * 1e6
        e = np.array(e)[60 * rate:] * 1e3
        print(f"{rate:4d} Hz {ppm:+4d} ppm: mean {e.mean():6.3f} std {e.std():5.3f} min {e.min():6.3f} max {e.max():6.3f} ms, largest change between two samples {np.abs(np.diff(e)).max():.3f} ms, {dt:.1f} us per sample, resets {c.resets}")
