"""No IMU data for a while, the scans go on, one of them is lost. The robot begins to walk and to turn meanwhile (synthetic).
What is left after the data are complete again?"""
import sys
import numpy as np
from realtime import _core
from realtime.config import g1
from realtime.geometry import inv, rotation_angle
from realtime.simulation.synthetic import walk
from realtime.simulation.world import World

w = World(name="room").floor(-6, -5, 6, 5).wall(-5, -4, 5, -4).wall(-5, 4, 5, 4).wall(-5, -4, -5, 4).wall(5, -4, 5, 4).box(2, 1, 0, 2.8, 2, 1.2)


def track(run, a, h, lost):
    """`a`: begin of the hole [s], `h`: its length, `lost`: which scan within it does not arrive, None: all do."""
    lio = _core.Lio(g1.core_config().lio)
    imu = run.imu[(run.imu[:, 0] < a) | (run.imu[:, 0] > a + h)]
    inside = [i for i, s in enumerate(run.scans) if s.t0 >= a - 1e-6 and s.t_end <= a + h + 1e-6]
    skip = None if lost is None else inside[lost]
    k, start, rows = 0, None, []
    for i, (s, T) in enumerate(zip(run.scans, run.truth)):
        j = np.searchsorted(imu[:, 0], s.t_end + 0.006)
        lio.add_imu_batch(imu[k:j]); k = j
        if i == skip:
            continue
        r = lio.process(s.t0, s.t_end, s.xyz, s.rel_time)
        if r.just_levelled:
            start = T @ inv(np.asarray(r.T_world_imu))
        if start is not None:
            E = inv(T) @ start @ np.asarray(r.T_world_imu)
            rows.append((r.t, np.linalg.norm(E[:3, 3]), np.degrees(rotation_angle(E[:3, :3])), r.ok, r.distorted, r.matched / max(1, r.points_match)))
    return rows


if __name__ == "__main__":
    for turn in (0.0, 0.5, 0.7, 1.0, -0.7):
        run = walk(w, 9.0, speed=0.5, seed=1, turn_rate=turn)
        for h in (1.0, 1.5, 1.9):
            for a in (2.6, 3.0):
                line = []
                for lost in (None, 0, 1, 3):
                    r = track(run, a, h, lost)
                    after = [x for x in r if x[0] > a + h + 0.15]
                    end = r[-1]
                    line.append(f"{'none' if lost is None else lost} lost: not used {sum(not x[3] for x in r):2d}, end {end[1]:.2f} m {end[2]:5.1f} deg{'  WRONG' if end[1] > 0.1 or end[2] > 3 else ''}")
                print(f"turning {turn:4.1f} rad/s from 3.0 s on, no IMU from {a} s for {h} s | " + " | ".join(line), flush=True)
