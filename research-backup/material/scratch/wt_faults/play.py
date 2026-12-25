"""Replays the recordings through the odometry of the front end. Prints the error 2 s after the outage. argv: dir, [key=value of LioConfig ...]"""
import pickle, sys, time, numpy as np
from pathlib import Path
from realtime.config import g1
from realtime.geometry import inv, rotation_angle
from realtime.runtime.front import FrontEnd
verbose = "-v" in sys.argv
args = [a for a in sys.argv[1:] if a != "-v"]
bad, rows = 0, []
for p in sorted(Path(args[0]).glob(args[1] if len(args) > 1 else "*.pkl")):
    r = pickle.load(open(p, "rb"))
    f, W, err = FrontEnd(g1.core_config(), session=1.0), None, []
    t0 = time.perf_counter()
    for e in r["events"]:
        if e[0] == "imu": f.on_imu(e[1])
        elif e[0] == "feet": f.on_feet(e[1], e[2])
        else:
            o, packet = f.on_scan(e[1])
            if o is None: continue
            T = np.asarray(o.lio.T_world_imu)
            if W is None and o.lio.levelled: W = e[2] @ inv(T)
            if W is None: continue
            E = inv(e[2]) @ W @ T
            err.append((o.t, np.linalg.norm(E[:3, 3]) * 100, np.degrees(rotation_angle(E[:3, :3])), f.session, o.lio.normalized_rms, f.drift_sigma, o.lio.position_sigma, bool(o.lio.distorted)))
            if verbose and o.t > r["t0"] - 0.25 and o.t < r["t1"] + 1.0: print("   ", " ".join(f"{x:.3f}" for x in err[-1]))
    last = err[-1]
    ok = last[1] < 10 and last[2] < 3 or last[3] != 1.0
    bad += not ok
    rows.append(ok)
    print(f"{r['name']:60s} error {last[1]:7.1f} cm {last[2]:6.2f} deg  drift {last[5]:.2f} rms {last[4]:.2f} {'new session' if last[3] != 1.0 else ''} {'' if ok else 'LOST'}", flush=True)
print(f"{len(rows) - bad} of {len(rows)} recovered")
