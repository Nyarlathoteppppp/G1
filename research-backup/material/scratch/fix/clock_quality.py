"""Old and new clock estimate side by side, synthetic arrivals: error of the converted stamp [ms]."""
import importlib.util, numpy as np
from realtime.synchronization.clock import ClockEstimator as New
s = importlib.util.spec_from_file_location("old", "/tmp/claude-0/s/952302915169/scratchpad/fix/clock_old.py"); m = importlib.util.module_from_spec(s); s.loader.exec_module(m); Old = m.ClockEstimator
def run(C, rate, seconds, drift, jitter, seed, late=lambda t: 0.0, slew=lambda t: 0.0, bursts=0.0):
    r, c, e = np.random.default_rng(seed), C(), []
    for t in np.arange(0, seconds, 1 / rate):
        h = t + slew(t)
        d = 0.001 + r.exponential(jitter) + late(t) + (r.uniform(0, 0.08) if r.random() < bursts else 0)
        e.append((t, c.update(t * (1 + drift) + 500.0, h + d) - h - 0.001))
    e = np.array(e); return e[e[:, 0] > 10, 1] * 1e3
for name, k in {"IMU 200 Hz, 30 ppm": dict(rate=200, seconds=150, drift=3e-5, jitter=0.002), "IMU 200 Hz, -80 ppm, bursts": dict(rate=200, seconds=150, drift=-8e-5, jitter=0.004, bursts=0.05),
                "camera 30 Hz, 40 ppm, bursts": dict(rate=30, seconds=400, drift=4e-5, jitter=0.002, bursts=0.05), "camera 5 Hz, 40 ppm": dict(rate=5, seconds=900, drift=4e-5, jitter=0.004),
                "IMU, host clock +500 ppm for 100 s": dict(rate=100, seconds=250, drift=3e-5, jitter=0.002, slew=lambda t: 5e-4 * min(max(t - 40, 0), 100)),
                "IMU, host clock -500 ppm for 100 s": dict(rate=100, seconds=250, drift=3e-5, jitter=0.002, slew=lambda t: -5e-4 * min(max(t - 40, 0), 100)),
                "IMU, transport +0.25 s from 40 s on": dict(rate=100, seconds=250, drift=3e-5, jitter=0.002, late=lambda t: 0.25 * (t > 40)),
                "IMU, transport +0.05 s for 60 s": dict(rate=100, seconds=250, drift=3e-5, jitter=0.002, late=lambda t: 0.05 * (40 < t < 100))}.items():
    o, n = (np.concatenate([run(C, seed=s, **k) for s in range(3)]) for C in (Old, New))
    f = lambda e: f"mean |e| {np.abs(e).mean():7.2f}  P99 {np.percentile(np.abs(e), 99):7.2f}  range {e.min():7.2f} .. {e.max():7.2f}"
    print(f"{name:38s} old {f(o)} | new {f(n)}")
