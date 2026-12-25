"""Cost of one search in a large map: nine copies of a stored map (simulation) side by side, 34 x 24 m each. The copies are turned by
different angles, so that they are not the same place for the search."""
import sys, time, resource
from pathlib import Path
import numpy as np
from realtime.config import g1
from realtime.geometry import make, rot, inv
from realtime.mapping.consistency import ConsistencyCheck
from realtime.runtime.stored import load_maps
work = Path(sys.argv[1])
c = g1.core_config()
q = np.load(work / "places.npz")
clouds, T = np.split(q["cloud"], np.cumsum(q["n"])[:-1]), q["T"]
def big(n):
    s = load_maps(work / "map0", c.color, c.backend)[1][0]
    from realtime.runtime.stored import COLOR
    for k in range(1, n):
        o = load_maps(work / "map0", c.color, c.backend)[1][0]
        d = o.hand_over(make(rot("z", 0.35 * k), [45.0 * (k % 3), 40.0 * (k // 3), 0.0]))
        m = s.backend.join(o.backend)
        s.color.load(*(d[x] for x in COLOR[:-1]), d["owner"] + m)
        s.grid.join(o.grid, m, [x.T_map_imu for x in s.backend.keyframes])
    return s
for n in (1, 3, 9):
    s = big(n)
    t0 = time.perf_counter(); check = ConsistencyCheck(s.grid, s.color); setup = time.perf_counter() - t0
    calls = []
    def timed(*a):
        t = time.perf_counter(); r = check(*a); calls.append(time.perf_counter() - t); return r
    ms = []
    for i in (0, 7, 20, 33, 41, 55, 90):
        t = time.perf_counter(); r = s.backend.relocalize(clouds[i], T[i], check=timed); ms.append(time.perf_counter() - t)
    print(f"{n} maps: {len(s.backend.keyframes)} keyframes, grid {s.grid.state.shape} cells of {s.grid.cell} m, first search {ms[0]:.2f} s, later p50 {np.median(ms[1:]):.2f} max {max(ms[1:]):.2f} s, "
          f"checks per search {len(calls) / len(ms):.1f}, one check p50 {np.median(calls) * 1e3:.0f} ms max {max(calls) * 1e3:.0f} ms, setup {setup:.2f} s, memory {resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1e6:.2f} GB", flush=True)
