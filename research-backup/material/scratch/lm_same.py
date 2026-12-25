"""LiDAR only: the map with and without the change must agree; time per update. Usage: lm_same.py OUT  (writes states), compares if OUT exists"""
import sys, os, time
root = sys.argv[2]
sys.path.insert(0, root)
import numpy as np
from realtime import _core
from realtime.config import g1
from realtime.simulation.synthetic import walk
from realtime.simulation.world import SCENES
print(_core.__file__)
world = SCENES["office"]()
run = walk(world, 14.0, speed=0.6, seed=1, start=(1.0, 1.0)) if False else walk(world, 14.0, speed=0.6, seed=1)
local = _core.LocalMap(g1.core_config().local_map)
local.assume_free(0.0, 0.0, 1.0, 0.0)
X = np.asarray(g1.T_IMU_LIDAR)
out, ms = [], []
for scan, T in zip(run.scans, run.truth):
    P = T @ X
    xyz = (scan.xyz @ P[:3, :3].T + P[:3, 3]).astype(np.float32)
    foot = np.array([T[0, 3], T[1, 3], 0.0])
    st = local.update(scan.t_end, xyz, P[:3, 3], foot)
    ms.append((st.ms_rays, st.ms_update, st.ms_ground, st.ms_total))
    out.append(np.asarray(local.state).copy())
out = np.array(out, np.uint8)
print("ms rays/update/ground/total P50", np.round(np.percentile(ms, 50, axis=0), 2), "P95", np.round(np.percentile(ms, 95, axis=0), 2))
if os.path.exists(sys.argv[1]):
    ref = np.load(sys.argv[1])
    d = ref != out
    print("cells that differ:", int(d.sum()), "of", int((ref != 0).sum()), "in scans", np.flatnonzero(d.any((1, 2)))[:10])
    if d.any(): 
        k, y, x = np.nonzero(d); print([(int(a), int(ref[a, b, c]), int(out[a, b, c])) for a, b, c in zip(k[:12], y[:12], x[:12])])
else:
    np.save(sys.argv[1], out)
