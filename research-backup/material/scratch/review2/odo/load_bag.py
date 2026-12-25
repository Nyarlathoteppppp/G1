"""Loads a recording once and keeps it as a pickle: rows of IMU (t, gyro, accel), arrival times, scans with arrival."""
import pickle, sys
from pathlib import Path
import numpy as np
from realtime.sensors.bag import BagReplay

HERE = Path(__file__).parent / "cache"


def load(name):
    f = HERE / f"{name}.pkl"
    if f.exists():
        return pickle.load(open(f, "rb"))
    imu, ia, scans, sa = [], [], [], []
    for e in BagReplay(f"/home/user/data/hr2kilo/{name}.bag").events(("imu", "scan")):
        if e.kind == "imu":
            imu.append(e.data), ia.append(e.recorded)
        else:
            scans.append((e.data.t0, e.data.t_end, e.data.xyz, e.data.rel_time)), sa.append(e.recorded)
    out = np.array(imu), np.array(ia), scans, np.array(sa)
    pickle.dump(out, open(f, "wb"))
    return out


if __name__ == "__main__":
    for n in sys.argv[1:]:
        imu, ia, scans, sa = load(n)
        t0 = np.array([s[0] for s in scans]); t1 = np.array([s[1] for s in scans])
        print(n, "imu", imu.shape, "scans", len(scans), "seconds", round(imu[-1, 0] - imu[0, 0], 1))
        print(" imu dt ms", np.round(np.percentile(np.diff(imu[:, 0]), [0, 1, 50, 99, 100]) * 1e3, 2))
        print(" scan span ms", np.round(np.percentile(t1 - t0, [0, 1, 50, 99, 100]) * 1e3, 2), "period", np.round(np.percentile(np.diff(t1), [0, 1, 50, 99, 100]) * 1e3, 2))
        print(" ratio pause/span", np.round(np.percentile(np.diff(t1) / (t1 - t0)[1:], [0, 1, 50, 99, 100]), 3))
        print(" imu delay ms", np.round(np.percentile(ia - imu[:, 0], [0, 1, 50, 99, 100]) * 1e3, 2), " scan delay ms", np.round(np.percentile(sa - t1, [0, 1, 50, 99, 100]) * 1e3, 2))
        d = np.diff(ia)
        print(" imu arrival gaps ms", np.round(np.percentile(d, [50, 90, 99, 99.9, 100]) * 1e3, 2), "gyro norm mean", np.linalg.norm(imu[:, 1:4], axis=1).mean().round(3))
        print(" gyro z-ish max", np.abs(imu[:, 1:4]).max(0).round(2))
