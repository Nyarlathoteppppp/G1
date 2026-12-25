import sys, numpy as np
from dataclasses import replace
from realtime import _core
print(_core.__file__)
import realtime.tests.test_lio as t
def with_link_hole(run, start, length):
    a = run.scans[0].t0 + start
    keep = [not (s.t_end > a and s.t_end < a + length) for s in run.scans]
    imu = run.imu[(run.imu[:, 0] < a) | (run.imu[:, 0] > a + length)]
    return replace(run, scans=[s for s, k in zip(run.scans, keep) if k], truth=[T for T, k in zip(run.truth, keep) if k], imu=imu)
for speed in (0.5,):
    rec = t.recording("room", 12.0, speed)
    for length in (0.6, 1.0, 1.55):
        e = [np.abs(t.track(with_link_hole(rec, s, length), legs=False)["error"][-10:]).max() for s in np.arange(6.0, 8.5, 0.25) + 0.07]
        print(speed, length, "largest error at the end [cm]", " ".join(f"{100*x:.1f}" for x in e), flush=True)
