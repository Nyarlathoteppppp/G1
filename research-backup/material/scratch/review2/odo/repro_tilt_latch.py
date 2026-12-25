"""REPRODUCTION. The real FrontEnd (odometry, state_at, safety gate at 50 Hz) on recordings of a real G1 that walks normally, all data
as recorded, nothing disturbed. The gate is armed; after every latched fault an operator arms it again 1 s later. How often does
it latch? Nothing is sent to a robot.

usage: repro_tilt_latch.py recording start stop [s]"""
import sys
from pathlib import Path
from types import SimpleNamespace
sys.path.insert(0, str(Path(__file__).parent))
from online import *
from realtime.runtime.front import FrontEnd
from realtime.sensors.types import LidarScan

name, start, stop = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
imu, ia, scans, sa = rebase(name)
f = FrontEnd(g1.core_config(), session=1.0)
ev = [(a, 0, k) for k, a in enumerate(ia) if start <= a <= stop] + [(a + 0.004, 1, k) for k, a in enumerate(sa) if start + 0.6 <= a <= stop]
ev = sorted(ev + [(t, 2, 0) for t in np.arange(start, stop, 0.02)])
latches, since, again, active, speed_all, w = [], None, None, 0, [], []
grab = {}
step = f.safety.step
f.safety.step = lambda x: (grab.update(x=x), step(x))[1]
for now, kind, k in ev:
    if kind == 0:
        f.on_imu(imu[k:k + 1])
    elif kind == 1:
        a, b, x, r = scans[k]
        f.on_scan(LidarScan(a, b, x, r))
    else:
        b = f.body_pose(now)
        f.commit(SimpleNamespace(command=np.zeros(3) if b is None else np.array(b[1])), now)
        s = f.guard(now)
        x = grab["x"]
        v = float(np.hypot(*x.velocity[:2]))
        if s.state.value == "active":
            active += 1; speed_all.append(v)
        if s.state.value == "latched" and again is None:
            again = now + 1.0
            latches.append((round(now, 2), s.reasons, round(x.tilt, 2), round(x.body_rate, 2), round(v, 2)))
        if (again is None or now >= again) and s.state.value != "active" and s.state.value != "hold" and f.safety.arm(now):
            again = None
print(f"{name} {start:.0f}-{stop:.0f} s: gate active for {active * 0.02:.0f} s, walking speed p50/p95 {np.percentile(speed_all, 50):.2f}/{np.percentile(speed_all, 95):.2f} m/s, latched {len(latches)} times")
print(" reasons:", {r: sum(r in l[1] for l in latches) for r in sorted({r for l in latches for r in l[1]})})
print(" (time, reasons, tilt rad, roll/pitch rate rad/s, speed m/s)")
for l in latches[:12]:
    print("  ", l)
