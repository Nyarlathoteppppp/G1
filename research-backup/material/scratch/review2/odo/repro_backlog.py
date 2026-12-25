"""All MID-360 messages reach the adapter `late` seconds later than before and it stays like that (a queue that is always full,
as with a consumer or a link that is too slow). The clock of the adapter, the age checks of the safety gate, the real age of the data.

usage: repro_backlog.py [late]      the second table is the same with clock.py from before the merge (99f93ec)"""
import importlib.util, sys
from pathlib import Path
import numpy as np
from realtime.g1_adapter import dds_source
from realtime.safety.supervisor import SafetyInput, SafetySupervisor, State

HERE = Path(__file__).parent


def estimator(path):
    s = importlib.util.spec_from_file_location("clock_x", path)
    m = importlib.util.module_from_spec(s); s.loader.exec_module(m)
    return m.ClockEstimator


def drive(kind, late, begin=20.0, seconds=110.0):
    dds_source.ClockEstimator = kind
    clock, gate, rng = dds_source.HostClock(), SafetySupervisor(), np.random.default_rng(0)
    delay = lambda t: 0.0008 + rng.exponential(0.0004) + (late if t >= begin else 0.0)
    # (arrival, kind, stamp of the device); the queue keeps the order
    ev = sorted([(t + delay(t), 0, t) for t in np.arange(0, seconds, 0.005)] + [(t + delay(t) + 0.002, 1, t) for t in np.arange(0.1, seconds, 0.1)])
    imu = scan = -np.inf                                 # host times of the newest IMU sample and scan, as the control process gets them
    true_scan, i, out, last, armed = -np.inf, 0, [], None, False
    for now in np.arange(0.5, seconds, 0.02):
        while i < len(ev) and ev[i][0] <= now:
            arrival, k, stamp = ev[i]; i += 1
            if k == 0:
                h = clock.update(stamp + 1000, arrival)
                imu = h if h is not None else imu
            else:
                h = clock.to_host(stamp + 1000)
                if h is not None and clock.plausible(h, arrival) and h > scan:
                    scan, true_scan = h, stamp
        o = gate.step(SafetyInput(now, lidar_age=now - scan, imu_age=now - imu, command=np.array([0.5, 0, 0]), command_age=0.0, velocity=np.array([0.5, 0, 0])))
        if not armed and now > 5:
            armed = gate.arm(now)                    # once, by the operator
        if gate.state.value != last:
            last = gate.state.value
            out.append(f"{now:7.2f} s {last:8s} {', '.join(o.reasons):28s} imu age {now - imu:6.3f} s, scan age {now - scan:6.3f} s as the gate sees it, {now - true_scan:6.3f} s in truth")
    return out, clock.resets


if __name__ == "__main__":
    late = float(sys.argv[1]) if len(sys.argv) > 1 else 0.3
    for name, kind in (("after the merge", estimator("/home/user/wt/r_odo/realtime/synchronization/clock.py")), ("before the merge", estimator(HERE / "old/realtime/synchronization/clock.py"))):
        out, resets = drive(kind, late)
        print(f"--- {name}: {late * 1e3:.0f} ms later from 20 s on; clock learned anew {resets} times")
        print("\n".join(out))
