"""One search per place and map on the stored benchmark data with the rule as it is in the working copy. Reads relo2, writes only here."""
import sys, time, json
from pathlib import Path
import numpy as np
from realtime.config import g1
from realtime.geometry import inv, make, rot, rotation_angle
from realtime.mapping.consistency import ConsistencyCheck
from realtime.runtime.stored import StoredMap

work, out = Path("/tmp/claude-0/s/952302915169/scratchpad/relo2"), Path(sys.argv[1])
c, rows, t0 = g1.core_config(), [], time.time()
for m in range(4):
    s = StoredMap.load(work / f"map{m}", c.color, c.backend)[0]
    W = np.load(work / f"map{m}_truth.npz")["T_world_map"]
    check = ConsistencyCheck(s.grid, s.color)
    for name in ("places", "places_changed"):
        q = np.load(work / f"{name}.npz")
        clouds, T, rng = np.split(q["cloud"], np.cumsum(q["n"])[:-1]), q["T"], np.random.default_rng(m)
        for i in range(len(T)):
            D = make(rot("z", float(rng.uniform(-np.pi, np.pi))), [*rng.uniform(-5, 5, 2), 0.0])
            r = s.backend.relocalize(clouds[i], D @ T[i], check=check)
            E = inv(inv(W) @ T[i]) @ r.T_map_imu
            rows.append(dict(map=m, set=name, place=i, ok=bool(r.ok), right=bool(np.linalg.norm(E[:3, 3]) < 0.3 and rotation_angle(E[:3, :3]) < 0.1)))
    print(m, len(rows), round(time.time() - t0), "s", flush=True)
out.write_text(json.dumps(rows))
for name in ("places", "places_changed"):
    r = [x for x in rows if x["set"] == name]
    print(name, "right", sum(x["ok"] and x["right"] for x in r), "wrong", sum(x["ok"] and not x["right"] for x in r), "unknown", sum(not x["ok"] for x in r))
