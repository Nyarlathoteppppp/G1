"""All candidates of every search on the stored benchmark data: match, contradiction, right or wrong. Reads relo2, writes only here."""
import sys, time, json
from pathlib import Path
import numpy as np
from realtime.config import g1
from realtime.geometry import inv, make, rot, rotation_angle
from realtime.mapping.consistency import ConsistencyCheck
from realtime.mapping import backend
from realtime.runtime.stored import StoredMap

work, out = Path("/tmp/claude-0/s/952302915169/scratchpad/relo2"), Path(sys.argv[1])
step = int(sys.argv[2]) if len(sys.argv) > 2 else 1
c, rows = g1.core_config(), []
old = backend.MapBackend.register
got = []
def spy(self, cloud, T0, ids=None):
    r = old(self, cloud, T0, ids)
    got.append(r)
    return r
backend.MapBackend.register = spy
t0 = time.time()
for m in range(4):
    s = StoredMap.load(work / f"map{m}", c.color, c.backend)[0]
    W = np.load(work / f"map{m}_truth.npz")["T_world_map"]
    check = ConsistencyCheck(s.grid, s.color)
    for name in ("places", "places_changed"):
        q = np.load(work / f"{name}.npz")
        clouds, T, rng = np.split(q["cloud"], np.cumsum(q["n"])[:-1]), q["T"], np.random.default_rng(m)
        for i in range(0, len(T), step):
            D = make(rot("z", float(rng.uniform(-np.pi, np.pi))), [*rng.uniform(-5, 5, 2), 0.0])
            got.clear()
            r = s.backend.relocalize(clouds[i], D @ T[i], check=check)
            true, cand = inv(W) @ T[i], []
            for g in got:
                E = inv(true) @ g.T
                k = check(g.T, clouds[i], s.backend.ground_at(g.T[:2, 3])) if g.converged and g.inlier_ratio >= 0.6 else None
                cand.append([round(float(g.inlier_ratio) if g.converged else 0.0, 4), *np.round(g.T[:3, 3], 3).tolist(), round(float(np.arctan2(g.T[1, 0], g.T[0, 0])), 3),
                             bool(np.linalg.norm(E[:3, 3]) < 0.3 and rotation_angle(E[:3, :3]) < 0.1), *([round(k.common, 2), round(k.new, 2), round(k.missing, 2), round(k.limit, 2)] if k else [0, 0, 0, 0])])
            rows.append(dict(map=m, set=name, place=i, ok=bool(r.ok), cand=cand))
    print(m, len(rows), round(time.time() - t0), "s", flush=True)
    out.write_text(json.dumps(rows))
