"""Which holes in the IMU data with one lost scan leave a wrong pose? Same data as the tests of the odometry."""
import sys
from dataclasses import replace
import numpy as np
from realtime.tests.test_lio import recording, track, with_hole
rate = float(sys.argv[1]); run = recording("room", 9.0, 0.5, rate)
for length in (1.6, 1.9):
    for start in (1.9, 2.1, 2.3, 2.5, 2.7):
        cut = with_hole(run, start, length, "imu")
        a = run.scans[0].t0 + start
        inside = [i for i, s in enumerate(run.scans) if s.t0 >= a and s.t_end <= a + length]
        out = []
        for lost in (0, 1, 3, 6):
            keep = [i != inside[lost] for i in range(len(run.scans))]
            r = track(replace(cut, scans=[s for s, k in zip(cut.scans, keep) if k], truth=[T for T, k in zip(cut.truth, keep) if k]), legs=False)
            out.append(round(float(np.abs(r["error"][-10:]).max()), 2))
        print(rate, length, start, "error at the end [m] with scan 0/1/3/6 of the hole lost:", out, flush=True)
