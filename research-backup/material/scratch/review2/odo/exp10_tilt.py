"""Tilt and body rate as the safety gate computes them, undisturbed recording of a real G1."""
import sys
from pathlib import Path
from types import SimpleNamespace
sys.path.insert(0, str(Path(__file__).parent))
from online import *
from realtime.runtime.front import FrontEnd
from realtime.sensors.types import LidarScan
for name in ("run", "spin"):
    imu, ia, scans, sa = rebase(name)
    f = FrontEnd(g1.core_config(), session=1.0)
    ev = sorted([(a, 0, k) for k, a in enumerate(ia)] + [(a + 0.004, 1, k) for k, a in enumerate(sa)] + [(t, 2, 0) for t in np.arange(0, ia[-1], 0.02)])
    rate, tilt, t_ = [], [], []
    for now, kind, k in ev:
        if kind == 0:
            f.on_imu(imu[k:k + 1])
        elif kind == 1:
            a, b, x, r = scans[k]
            f.on_scan(LidarScan(a, b, x, r))
        else:
            grab = {}
            step = f.safety.step
            f.safety.step = lambda x: (grab.update(x=x), step(x))[1]
            f.guard(now)
            f.safety.step = step
            if f.snapshot is not None:
                rate.append(grab["x"].body_rate), tilt.append(grab["x"].tilt), t_.append(now)
    rate, tilt, t_ = map(np.array, (rate, tilt, t_))
    c = f.cfg.safety
    print(name, "gate cycles", len(rate), "| roll/pitch rate rad/s p50/95/99/99.9/max", np.round(np.percentile(rate, [50, 95, 99, 99.9, 100]), 2), "limit", c.max_body_rate, "over the limit", int((rate > c.max_body_rate).sum()), "at", np.round(t_[rate > c.max_body_rate], 2)[:12],
          "| tilt rad p50/99/max", np.round(np.percentile(tilt, [50, 99, 100]), 3), "limit", c.max_tilt)
