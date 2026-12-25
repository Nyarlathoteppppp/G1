import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).parent))
import numpy as np
from exp3_clock import new, old
import importlib

sys.path.insert(0, "/home/user/wt/r_odo")
from realtime.g1_adapter import dds_source


class Host(dds_source.HostClock):
    kind = new

    def __init__(self, **kw):
        super().__init__(**kw)
        self._est = self.kind(jump=self.max_delay)


class HostOld(Host):
    kind = old


def series(cls, stamp, arrival, **kw):
    c = cls(**kw)
    return np.array([np.nan if (v := c.update(s, a)) is None else v for s, a in zip(stamp, arrival)]), c


def show(what, t, stamp, arrival, classes, after, **kw):
    for name, cls in classes:
        h, c = series(cls, stamp, arrival, **kw)
        e = (h - t) * 1e3
        m = t > after
        ok = np.isfinite(h)
        b = np.diff(h[ok])
        bad = m & ~(np.abs(e) < 15)                         # also those that are not converted
        first = t[m & ok & (np.abs(e) < 15)]
        end = t[bad].max() if bad.any() else after
        steps = np.abs(np.diff(e[ok]))
        print(f"{what:58s} {name:8s} largest error after {np.nanmax(np.abs(e[m])):8.1f} ms, right again {end - after:6.1f} s after the event, not converted {np.isnan(h[m]).sum() / max(1, len(t)) * t[-1]:5.1f} s, "
              f"going back {int((b <= 0).sum()):3d}, largest step {steps.max():7.1f} ms, resets {c.resets}", flush=True)


def main():
    rng = np.random.default_rng(1)
    dds = lambda n: 0.0005 + rng.exponential(0.0003, n)
    usb = lambda n: 0.004 + rng.exponential(0.004, n)
    est, host = [("est old", old), ("est new", new)], [("host old", HostOld), ("host new", Host)]
    for label, rate, delay, classes in (("IMU 200 Hz", 200, dds, est + host), ("camera 30 Hz", 30, usb, est)):
        T = 200.0
        t = np.arange(int(T * rate)) / rate
        a = np.maximum.accumulate(t + delay(len(t)))
        for step in (-0.02, -0.1, -0.13, -0.3, 0.02, 0.1, 0.3, 2.0, -2.0):
            show(f"{label}: sensor clock steps by {step} s", t, t + 1000 + np.where(t > 50, step, 0), a, classes, 50)
        for gap in (5, 40, 100):
            for late in (0.0, 0.1):
                k = (t < 50) | (t > 50 + gap)
                d = np.where((t > 50 + gap) & (t < 50 + gap + 0.1), late, 0)
                show(f"{label}: nothing for {gap} s, then {late * 1e3:.0f} ms late for 0.1 s", t[k], t[k] * (1 + 50e-6) + 1000, np.maximum.accumulate(a[k] + d[k]), classes, 50 + gap)
        for more in (0.01, 0.03, 0.06, 0.1):
            d = np.where((t > 50) & (t < 150), more, 0)
            show(f"{label}: all delays {more * 1e3:.0f} ms longer from 50 to 150 s", t, t + 1000, np.maximum.accumulate(a + d), classes, 50)


if __name__ == "__main__":
    main()
