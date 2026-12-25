"""Sensor clocks that drift, step and pause: error and order of the converted stamps, before and after the merge."""
import importlib.util, sys, time
import numpy as np
from pathlib import Path

HERE = Path(__file__).parent


def module(path):
    s = importlib.util.spec_from_file_location("clock_" + str(abs(hash(path))), path)
    m = importlib.util.module_from_spec(s); s.loader.exec_module(m)
    return m.ClockEstimator


new, old = module("/home/user/wt/r_odo/realtime/synchronization/clock.py"), module(str(HERE / "old/realtime/synchronization/clock.py"))


def run(cls, t, stamp, arrival, **kw):
    c = cls(**kw)
    out, size, dur = np.empty(len(t)), 0, 0.0
    for i in range(len(t)):
        out[i] = c.update(stamp[i], arrival[i])
        size = max(size, len(c._hull))
    return out, c, size


def report(what, rate, seconds, clock, delay, rng, **kw):
    t = np.arange(int(rate * seconds)) / rate
    stamp, d = clock(t), delay(t, rng)
    arrival = np.maximum.accumulate(t + d)                     # a queue keeps the order
    for name, cls in (("old", old), ("new", new)):
        a = time.perf_counter()
        h, c, size = run(cls, t, stamp, arrival, **kw)
        us = (time.perf_counter() - a) / len(t) * 1e6
        e = (h - t) * 1e3
        s = e[int(len(t) * 0.05):]
        back = np.diff(h)
        ok = np.diff(stamp) > 0
        print(f"{what:42s} {name}: error ms p1/50/99/max {np.percentile(s, 1):8.2f} {np.percentile(s, 50):8.2f} {np.percentile(s, 99):8.2f} {np.abs(s).max():9.2f} | "
              f"converted stamps that go back {int((back[ok] <= 0).sum()):4d}, largest step of the error {np.abs(np.diff(e)).max():8.2f} ms | resets {c.resets} hull {size} {us:.0f} us", flush=True)


if __name__ == "__main__":
    rng = np.random.default_rng(0)
    usb = lambda t, r: 0.004 + r.exponential(0.004, len(t))
    dds = lambda t, r: 0.0005 + r.exponential(0.0003, len(t))
    for name, rate, delay in (("IMU 200 Hz", 200, dds), ("camera 30 Hz", 30, usb), ("camera 5 Hz", 5, usb)):
        n = 300 if rate == 200 else 1200
        for ppm in (0, 50, -50, 150, 300, -300):
            report(f"{name}, drift {ppm} ppm", rate, n, lambda t: t * (1 + ppm * 1e-6) + 1000, delay, rng)
