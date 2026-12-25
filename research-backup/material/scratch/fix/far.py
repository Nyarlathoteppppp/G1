"""Are obstacles real that the local map sees 4.5 m to 6.4 m away on ground that was free before? far.py BAG STOP"""
import sys, numpy as np
from realtime.benchmarks.long_run import replay, TOPICS
from realtime.sensors.bag import BagReplay
from realtime.runtime.core import RealtimeCore
from realtime.config import g1
import inspect, realtime.benchmarks.long_run as lr
src = inspect.getsource(lr.main)
bag, stop = sys.argv[1], float(sys.argv[2])
cfg = g1.core_config(); cfg.imu_delay = 0.0087
core = RealtimeCore(cfg)
cell, R = 0.05, 4.5
last, asked, free_after, solid_after, seconds, per = -9, {}, {}, {}, 0, []
def cells(mask, local, T):
    y, x = np.nonzero(mask)
    p = (np.column_stack([x, y]) + 0.5) * cell + np.asarray(local.grid_origin)
    q = p @ T[:2, :2].T + T[:2, 3]
    return np.floor(q / cell).astype(int), p
for out, loop in replay(BagReplay(bag, TOPICS) if "topics" in inspect.signature(BagReplay).parameters or True else None, core, 0.0, stop):
    if out.t - last < 1.0 or not len(core.grid.patches): continue
    last, seconds = out.t, seconds + 1
    pk = core.map.packet; L, T, me = pk.local, core.backend.T_map_odom, pk.T_odom_imu[:2, 3]
    s = np.asarray(L.state)
    ob, p = cells(s == 2, L, T); d = np.linalg.norm(p - me, axis=1)
    fr, pf = cells(s == 1, L, T); df = np.linalg.norm(pf - me, axis=1)
    near_ob = set(map(tuple, ob[d < R])); near_fr = set(map(tuple, fr[df < R]))
    for c in list(asked):                                                       # what is it from close by?
        if c in free_after or c in solid_after: continue
        if any((c[0] + a, c[1] + b) in near_ob for a in (-1, 0, 1) for b in (-1, 0, 1)): solid_after[c] = out.t
        elif c in near_fr: free_after[c] = out.t
    g = core.grid; o = np.round(np.asarray(g.origin) / cell).astype(int); G = g.state
    far = ob[d >= R]; k = far - o; ok = (k >= 0).all(1) & (k[:, 0] < G.shape[1]) & (k[:, 1] < G.shape[0])
    far, k = far[ok], k[ok]; new = far[G[k[:, 1], k[:, 0]] == 1]
    per.append(len(new))
    for c in map(tuple, new): asked.setdefault(c, out.t)
per = np.array(per)
print(f"{bag.split('/')[-1]}: {seconds} s; far obstacles on ground that was free: cells per second P50/P95/max {np.percentile(per,50):.0f}/{np.percentile(per,95):.0f}/{per.max()}, "
      f"different cells {len(asked)}, later seen from within 4.5 m: solid {len(solid_after)}, free {len(free_after)}")
delay = [solid_after[c] - asked[c] for c in solid_after]; 
if delay: print("  known earlier by P50/P95", np.round(np.percentile(delay, [50, 95]), 1), "s")
