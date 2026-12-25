"""Why does a refused place stay a rival? For every place that the new rule has lost: which part of the structure that is new at the rival
does the winner explain, and where in the map lies the rest at the winner?"""
import pickle, sys
from pathlib import Path
import numpy as np
from realtime.config import g1
from realtime.geometry import make, rot
from realtime.mapping.consistency import ConsistencyCheck
from realtime.mapping.global_grid import FREE
from realtime.runtime.stored import load_maps
work = Path(sys.argv[1])
c = g1.core_config()
for f in ("reloc_places.pkl", "reloc_places_changed.pkl"):
    rows = pickle.load(open(Path(__file__).parent / f, "rb"))
    q = np.load(work / f"{rows[0]['set']}.npz")
    clouds, T = np.split(q["cloud"], np.cumsum(q["n"])[:-1]), q["T"]
    tot = []
    for m in range(4):
        s = load_maps(work / f"map{m}", c.color, c.backend)[1][0]
        check = ConsistencyCheck(s.grid, s.color)
        for r in [r for r in rows if r["map"] == m and r["old"][0] is True and r["new"][0] is None]:
            i, log = r["place"], []
            def spy(P, cloud, ground):
                k = check(P, cloud, ground); log.append((P, k)); return k
            s.backend.relocalize(clouds[i], r["D"] @ T[i], check=spy)
            best = next((x for x in log if x[1].ok), None)
            if best is None:
                continue
            P, win = best
            p = (clouds[i] @ P[:3, :3].T + P[:3, 3])
            k, inside = check._cells(p[:, :2])
            st, d = np.zeros(len(p), int), np.full(len(p), 9.0)
            st[inside], d[inside] = check.state[k[:, 1], k[:, 0]], check.esdf[k[:, 1], k[:, 0]]
            for P2, k2 in log:
                if k2.ok or not k2.ok_beside(win) or np.linalg.norm(P2[:3, 3] - P[:3, 3]) < 0.5:
                    continue
                new = k2.points < 0
                share = float((win.points[new] > 0).mean())
                near = float((d[new] < 0.175).mean())          # structure of the map within the same distance, whatever the state of the cell
                near3 = float((d[new] < 0.3).mean())
                unknown = float((st[new] < FREE).mean())
                tot.append((share, near, near3, unknown))
                if r["near"] < 2:
                    print(f"{rows[0]['set']} map {m} place {i} (keyframe {r['near']:.1f} m): rival new {k2.new:.2f} missing {k2.missing:.2f} limit {k2.limit:.2f} m | new structure explained by the winner: {share:.2f} as coded, "
                          f"{near:.2f} within 0.175 m of mapped structure, {near3:.2f} within 0.3 m; in cells of unknown state {unknown:.2f} | refused if explained: {k2.missing + k2.new * near > k2.limit}")
                break
    t = np.array(tot)
    print(f"{rows[0]['set']}: {len(t)} lost places, share explained as coded {np.round(np.median(t[:, 0]), 2)}, within 0.175 m {np.round(np.median(t[:, 1]), 2)}, within 0.3 m {np.round(np.median(t[:, 2]), 2)}, unknown cells {np.round(np.median(t[:, 3]), 2)} (medians)")
