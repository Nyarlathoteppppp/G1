"""A robot stands at a place of a stored map and is looked up again and again with new scans (simulation), as `StoredMap.look` does it
every 10 s. Is it recognised at all? Rule after the merge, and before it (places that contradict the map are no rivals)."""
import pickle, sys
from pathlib import Path
import numpy as np
from realtime.benchmarks import relocalisation as rl
from realtime.config import g1
from realtime.geometry import inv, rotation_angle
from realtime.mapping.consistency import Consistency
from realtime.runtime.stored import load_maps

work, tries = Path(sys.argv[1]), int(sys.argv[2])
rows = [r for f in ("reloc_places.pkl", "reloc_places_changed.pkl") for r in pickle.load(open(Path(__file__).parent / f, "rb"))]
lost = [(r["set"], r["map"], r["place"], r["near"]) for r in rows if r["old"][0] is True and r["new"][0] is None and r["near"] < float(sys.argv[3])]
print(len(lost), "places closer than", sys.argv[3], "m to a keyframe in sight were lost by the new rule")
c, beside = g1.core_config(), Consistency.ok_beside
T = np.load(work / "places.npz")["T"]
for name, m, i, near in lost:
    changed = name != "places"
    s = load_maps(work / f"map{m}", c.color, c.backend)[1][0]
    truth = inv(np.load(work / f"map{m}_truth.npz")["T_world_map"]) @ T[i]
    # the same people and the same door, other noise of the scans
    clouds = []
    for k in range(tries):
        scan, rng = rl.Mid360 if hasattr(rl, "Mid360") else None, None
        import realtime.simulation.sensors as ss
        real = np.random.default_rng
        np.random.default_rng = lambda seed=None, k=k: real(seed + 7919 * k if seed == 1000 + i else seed)
        try:
            clouds.append(rl._scan((i, T[i], changed)))
        finally:
            np.random.default_rng = real
    out = []
    for rule in ("before", "after"):
        Consistency.ok_beside = beside if rule == "after" else (lambda self, other: False)
        s.forget()
        now, answer, single = 0.0, None, 0
        for k in range(tries):
            now += 11.0
            T_odom = T[i]
            r = s.look(now, clouds[k], T_odom)
            single += s.T is not None
            if r is not None:
                E = inv(truth) @ r @ T_odom
                answer = (k + 1, "right" if np.linalg.norm(E[:3, 3]) < 0.3 and rotation_angle(E[:3, :3]) < 0.1 else "WRONG")
                break
        out.append(f"{rule}: {'recognised with search %d, %s' % answer if answer else 'NOT RECOGNISED in %d searches (%d gave a pose)' % (s.searches, single)}")
        s.searches = 0
    Consistency.ok_beside = beside
    print(f"{name} map {m} place {i}, keyframe {near:.1f} m away | " + " | ".join(out), flush=True)
