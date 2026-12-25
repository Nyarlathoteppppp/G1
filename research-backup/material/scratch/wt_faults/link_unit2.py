import sys, time, pickle, numpy as np
from pathlib import Path
from realtime import _core
import realtime.tests.test_lio as t
from realtime.simulation.synthetic import walk
from realtime.simulation.world import World
room = lambda: World(name="room").floor(-6, -5, 6, 5).wall(-5, -4, 5, -4).wall(-5, 4, 5, 4).wall(-5, -4, -5, 4).wall(5, -4, 5, 4).box(2, 1, 0, 2.8, 2, 1.2)
f = Path(sys.argv[1])
if not f.exists():
    pickle.dump({r: walk(room(), 9.0, speed=0.5, seed=1, turn_rate=r) for r in (0.6, 1.0)}, open(f, "wb"))
recs = pickle.load(open(f, "rb"))
import inspect
src = inspect.getsource(t.with_hole)
from dataclasses import replace
def with_link_hole(run, start, length):
    a = run.scans[0].t0 + start
    keep = [not (s.t_end > a and s.t_end < a + length) for s in run.scans]
    imu = run.imu[(run.imu[:, 0] < a) | (run.imu[:, 0] > a + length)]
    return replace(run, scans=[s for s, k in zip(run.scans, keep) if k], truth=[T for T, k in zip(run.truth, keep) if k], imu=imu)
for rate, rec in recs.items():
    for length in (0.8, 1.2, 1.6):
        out = []
        for start in (2.0, 2.2, 2.4, 2.6):
            r = t.track(with_link_hole(rec, start + 0.07, length), legs=False)
            out.append(f"{100*np.abs(r['error'][-10:]).max():.1f}")
        print("rate", rate, "hole", length, "error at the end [cm]", *out, flush=True)
