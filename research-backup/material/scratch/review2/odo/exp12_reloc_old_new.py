"""One search per map and place of the benchmark data (simulation), evaluated with the rule before and after the merge.
usage: exp12_reloc_old_new.py WORK out.pkl maps(comma) set"""
import pickle, sys, time
from pathlib import Path
import numpy as np
from realtime.benchmarks import relocalisation as rl
from realtime.config import g1
from realtime.geometry import inv, make, rot, rotation_angle, transform
from realtime.mapping.consistency import ConsistencyCheck
from realtime.runtime.stored import load_maps
from realtime.simulation.world import SCENES

work, out, maps, name = Path(sys.argv[1]), sys.argv[2], [int(x) for x in sys.argv[3].split(",")], sys.argv[4]
c = g1.core_config()
q = np.load(work / f"{name}.npz")
clouds, T = np.split(q["cloud"], np.cumsum(q["n"])[:-1]), q["T"]
P = T[:, :3, 3]
scene = SCENES["office"]().scene()[0]
rows = []


def decide(found, cons, cfg, old):
    """The end of MapBackend.relocalize. `old`: only places that do not contradict the map stay rivals."""
    good = [(s, r, k) for (s, r), k in zip(found, cons) if s >= cfg.reloc_inlier]
    best = next((f for f in good if f[2].ok), None)
    if best is None:
        return None, "all refused"
    others = [(s, r) for s, r, k in good if k is not best[2] and (k.ok or (not old and k.ok_beside(best[2])))]
    f = [best[:2]] + others + [x for x in found if x[0] < cfg.reloc_inlier]
    second = 0.0
    for s, r in f[1:]:
        d = inv(best[1].T) @ r.T
        if np.linalg.norm(d[:3, 3]) > 0.5 or rotation_angle(d[:3, :3]) > 0.15:
            second = s
            break
    return (best[1].T, best[2]) if best[0] - second >= cfg.reloc_margin else None, f"{best[0]:.2f} vs {second:.2f}"


for m in maps:
    s = load_maps(work / f"map{m}", c.color, c.backend)[1][0]
    X = np.load(work / f"map{m}_truth.npz")["T_world_map"]
    check, rng = ConsistencyCheck(s.grid, s.color), np.random.default_rng(m)
    keys = [transform(X, k.T_map_imu[:3, 3][None])[0] for k in s.backend.keyframes]

    def visible(p, r):
        d = r - p; n = np.linalg.norm(d)
        return n < 1e-6 or scene.cast(p[None].astype(np.float32), (d / n)[None].astype(np.float32), 50.0)[0][0] > n - 0.05
    log = []
    reg = s.backend.register
    s.backend.register = lambda *a, **k: (log.append(reg(*a, **k)), log[-1])[1]
    for i in range(len(T)):
        D = make(rot("z", float(rng.uniform(-np.pi, np.pi))), [*rng.uniform(-5, 5, 2), 0.0])
        log.clear()
        t0 = time.perf_counter()
        r = s.backend.relocalize(clouds[i], D @ T[i], check=check)
        ms = (time.perf_counter() - t0) * 1e3
        found = sorted([(x.inlier_ratio if x.converged else 0.0, x) for x in log], key=lambda f: -f[0])
        cons = [check(x.T, clouds[i], s.backend.ground_at(x.T[:2, 3])) if a >= c.backend.reloc_inlier else None for a, x in found]
        truth = inv(X) @ T[i]
        ok = lambda M: bool(np.linalg.norm((inv(truth) @ M)[:3, 3]) < 0.3 and rotation_angle((inv(truth) @ M)[:3, :3]) < 0.1)
        res = {}
        for key, old in (("old", True), ("new", False)):
            a, why = decide(found, cons, c.backend, old)
            res[key] = (None if a is None else ok(a[0]), why)
        assert (res["new"][0] is None) == (not r.ok), (res, r.ok)
        rows.append({"set": name, "map": m, "place": i, "near": min((float(np.linalg.norm(k - P[i])) for k in keys if visible(P[i], k)), default=99.0), "ms": ms,
                     "old": res["old"], "new": res["new"], "D": D,
                     "cand": [(round(a, 3), ok(x.T), None if k is None else (round(k.common, 1), round(k.new, 2), round(k.missing, 2), round(k.limit, 2), k.ok)) for (a, x), k in zip(found, cons)]})
    pickle.dump(rows, open(out, "wb"))
    n = lambda k, v: sum(r[k][0] is v for r in rows if r["map"] == m)
    print(name, "map", m, "old right/wrong/unknown", n("old", True), n("old", False), n("old", None), "| new", n("new", True), n("new", False), n("new", None), "| ms p50", round(np.median([r["ms"] for r in rows])), flush=True)
