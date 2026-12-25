"""REPRODUCTION. All messages of the MID-360 reach the adapter `late` seconds later than before, and it stays like that (a queue
that is always full: consumer, driver or link too slow). Recording of a real G1 (run.bag, 90 s), played through the real SensorHub
(message decoding, HostClock), the real rings, the real FrontEnd (odometry, local map) and the real safety gate, in virtual time.
Nothing is sent to a robot.

usage: repro_clock_delay.py [late seconds] [old]        `old`: clock.py from before the merge (99f93ec), everything else as merged"""
import importlib.util, os, sys
from pathlib import Path
from types import SimpleNamespace
sys.path.insert(0, str(Path(__file__).parent))
import numpy as np
from load_bag import load
from realtime.config import g1
from realtime.g1_adapter import dds_source, messages as M
from realtime.runtime import contract
from realtime.runtime.front import FrontEnd
from realtime.sensors.types import LidarScan

BEGIN = 20.0


def run(late, old=False, stop=90.0):
    if old:
        s = importlib.util.spec_from_file_location("clock_old", Path(__file__).parent / "old/realtime/synchronization/clock.py")
        m = importlib.util.module_from_spec(s); s.loader.exec_module(m)
        dds_source.ClockEstimator = m.ClockEstimator
    imu, ia, scans, sa = load("run")
    z = scans[0][0]
    prefix = f"rv{os.getpid()}_"
    hub = dds_source.SensorHub(prefix=prefix)
    R, C = contract.ring(contract.IMU, prefix=prefix), contract.ring(contract.SCAN, prefix=prefix)
    front = FrontEnd(g1.core_config(), session=1.0)
    delay = lambda t: late if t - z >= BEGIN else 0.0
    ev = [(a - z + delay(a), 0, k) for k, a in enumerate(ia)] + [(a - z + delay(a), 1, k) for k, a in enumerate(sa)]
    ev += [(t, 2, 0) for t in np.arange(0.0, stop, 0.02)]
    ev.sort()
    waiting, newest, out, last, armed, walked = [], -np.inf, [], None, False, []
    try:
        for now, kind, k in ev:
            if now > stop:
                break
            if kind == 0:
                hub.on_imu(M.encode_imu(imu[k, 0], imu[k, 1:4], imu[k, 4:7] / M.GRAVITY), now + 100)
                rows = []
                while (m := R.read()) is not None:
                    rows.append(m[1])
                if rows:
                    front.on_imu(np.concatenate(rows) - np.r_[100.0, np.zeros(6)])
            elif kind == 1:
                t0, t1, xyz, rel = scans[k]
                p = np.zeros(len(xyz), M.FACTORY_POINT)
                p["x"], p["y"], p["z"], p["time"] = xyz[:, 0], xyz[:, 1], xyz[:, 2], rel * 1e9
                hub.on_cloud(M.encode_cloud(t0, p), now + 100)
                while (m := C.read()) is not None:
                    waiting.append((now, m, t1 - z))
            while waiting and (front.last_imu >= waiting[0][1][0][1] - 100 or now >= waiting[0][0] + 0.03):
                _, ((a, b, *_), q), true = waiting.pop(0)
                if front.on_scan(LidarScan(a - 100, b - 100, q[:, :3], q[:, 3]))[1] is not None:
                    newest = true
            if kind == 2:
                b = front.body_pose(now)                          # the planner "commands" what the recorded robot does
                front.commit(SimpleNamespace(command=np.zeros(3) if b is None else np.array(b[1])), now)
                s = front.guard(now)
                if not armed and now > 6:
                    armed = front.safety.arm(now)
                seen = now - front.last_scan.t if front.last_scan is not None else np.inf
                if s.state.value == "active":
                    walked.append((now, now - newest, seen))
                key = s.state.value
                if key != last:
                    last = key
                    out.append(f"{now:7.2f} s  {key:8s} {', '.join(s.reasons):36s} newest scan: {seen:6.3f} s old for the gate, {now - newest:6.3f} s in truth")
    finally:
        R.close(), C.close(), hub.close()
    print(f"--- clock.py {'before' if old else 'after'} the merge, everything {late * 1e3:.0f} ms later from {BEGIN:.0f} s on; clock learned anew {hub.clock.resets} times, problems reported {hub.problems()}")
    print("\n".join(out))
    w = np.array([x for x in walked if x[0] > BEGIN + 1.0])
    if len(w):
        print(f"released commands after {BEGIN + 1:.0f} s: {len(w)}, age of the newest scan at that time: gate believes at most {w[:, 2].max():.3f} s, in truth up to {w[:, 1].max():.3f} s (limit 0.30 s)")
    else:
        print(f"released commands after {BEGIN + 1:.0f} s: 0")


if __name__ == "__main__":
    run(float(sys.argv[1]) if len(sys.argv) > 1 else 0.3, "old" in sys.argv[2:])
