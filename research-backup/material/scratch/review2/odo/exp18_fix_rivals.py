"""All places of the benchmark at which the rules before and after the merge give another answer, searched once more with the code of the
working copy that runs this script. (Elsewhere no rule in between can give another answer: it has at least the rivals of the old
one and at most those of the new one.)"""
import pickle, sys
from pathlib import Path
import numpy as np
from realtime.config import g1
from realtime.geometry import inv, rotation_angle
from realtime.mapping.consistency import ConsistencyCheck
from realtime.runtime.stored import load_maps
import realtime
work = Path(sys.argv[1])
c = g1.core_config()
print("code:", realtime.__path__ if hasattr(realtime, "__path__") else realtime)
for f in ("reloc_places.pkl", "reloc_places_changed.pkl"):
    rows = pickle.load(open(Path(__file__).parent / f, "rb"))
    q = np.load(work / f"{rows[0]['set']}.npz")
    clouds, T = np.split(q["cloud"], np.cumsum(q["n"])[:-1]), q["T"]
    same = {v: sum(r["new"][0] is v for r in rows if r["old"][0] is r["new"][0]) for v in (True, False, None)}
    got = {True: 0, False: 0, None: 0}
    was = {}
    for m in range(4):
        s = load_maps(work / f"map{m}", c.color, c.backend)[1][0]
        X = np.load(work / f"map{m}_truth.npz")["T_world_map"]
        check = ConsistencyCheck(s.grid, s.color)
        for r in [r for r in rows if r["map"] == m and r["old"][0] is not r["new"][0]]:
            i = r["place"]
            a = s.backend.relocalize(clouds[i], r["D"] @ T[i], check=check)
            E = inv(inv(X) @ T[i]) @ a.T_map_imu
            v = None if not a.ok else bool(np.linalg.norm(E[:3, 3]) < 0.3 and rotation_angle(E[:3, :3]) < 0.1)
            got[v] += 1
            key = (r["old"][0], v); was[key] = was.get(key, 0) + 1
    n = lambda k, v: sum(r[k][0] is v for r in rows)
    print(f"{rows[0]['set']}: right/wrong/unknown  before the merge {n('old', True)}/{n('old', False)}/{n('old', None)}  after {n('new', True)}/{n('new', False)}/{n('new', None)}  "
          f"this code {same[True] + got[True]}/{same[False] + got[False]}/{same[None] + got[None]}   (before -> this code: {was})", flush=True)
