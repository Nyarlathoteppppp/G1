"""mix.py SCENE LEGS SEEDS..: moving robot, clutter, two walkers who pass close to things. Errors of the tracks, false tracks, static returns that do not get into the map."""
import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review3/tracker/p")
from probe import *
from false1 import ROUTES, route, gait
from duo import hull_open

def stroll(world, rng, seconds, box, clear=0.27, legs=False, start_near=None):
    """way points with at least `clear` between the centre and every thing, pauses now and then"""
    def ok(a, b):
        return all(world.clearance(a + s * (b - a), 1.7) > clear for s in np.linspace(0, 1, max(2, int(np.linalg.norm(b - a) / 0.05))))
    while True:
        p = np.array([rng.uniform(box[0], box[2]), rng.uniform(box[1], box[3])])
        if world.clearance(p, 1.7) > clear: break
    t = 0.0; K = [(0.0, *p)]
    while t < seconds:
        for _ in range(400):
            q = np.array([rng.uniform(box[0], box[2]), rng.uniform(box[1], box[3])])
            if 0.6 < np.linalg.norm(q - p) < 5 and ok(p, q): break
        else: q = p
        v = rng.choice([0.5, 0.8, 1.0, 1.2]); t += max(np.linalg.norm(q - p) / v, 0.1); K.append((t, *q)); p = q
        if rng.random() < 0.35: t += rng.uniform(0.5, 2.5); K.append((t, *p))
    return Path(*K, legs=legs)

if __name__ == "__main__":
    scene, legs = sys.argv[1], sys.argv[2] == "legs"; make, pts = ROUTES[scene]; box = (0.5, -3.3, 10.0, 3.3); rows = []; false = {}; unreg = []; events = []
    for seed in [int(x) for x in sys.argv[3:]]:
        mv, T = route(pts); mv = gait(mv); W = make(); rng = np.random.default_rng(1000 + seed); ppl = [stroll(W, rng, T, box, legs=legs) for _ in range(3)]
        streak = {}
        for f in simulate(W, ppl, T, mv, seed=seed):
            t, m = f["t"], f["m"]
            if t < 1.5: continue
            now = mask(m); eye = f["eye"][:2]; tr = [k for k in m.tracks if counted(k)]
            for i, p in enumerate(f["people"]):
                n = int((f["who"] == i).sum()); r = float(np.linalg.norm(p - eye))
                if n < 30 or r > 4.0 or r < 0.7: continue
                d, c = cover(f, i); o = hull_open(f, i); k = min(tr, key=lambda k: np.linalg.norm(k.position - p), default=None)
                ev = float(np.linalg.norm(k.velocity - f["vel"][i])) if k is not None and d < 0.6 else np.nan
                rows.append((seed, t, i, r, d, c, o, ev, k.radius if k is not None else 0))
                if o > 0.6: events.append((seed, round(t, 1), i, np.round(p, 2).tolist(), "robot", np.round(eye, 2).tolist(), "n", n, "track", round(d, 2), "cells", c, "open", round(o, 2)))
            for k in tr:
                dmin = min(np.linalg.norm(k.position - p) for p in f["people"])
                if dmin > 0.6 and np.linalg.norm(k.position - eye) < 5:
                    e = false.setdefault((seed, k.id), dict(t=round(t, 1), n=0, v=0, p=np.round(k.position, 2).tolist(), robot=np.round(eye, 2).tolist(), walks=False)); e["n"] += 1; e["v"] = max(e["v"], round(float(np.linalg.norm(k.velocity)), 2)); e["walks"] |= HAS_WALKS and k.walks; e["last"] = np.round(k.position, 2).tolist()
            # static returns, 0.12 .. 1.4 m high, in columns that are not obstacles although they were hit twice in this scan and twice in the one before
            s = (f["who"] < 0) & (f["xyz"][:, 2] > 0.12) & (f["xyz"][:, 2] < 1.4); xy = f["xyz"][s][:, :2]; img = np.zeros(now.shape, int)
            np.add.at(img, (np.clip(np.floor(xy[:, 1] / CELL).astype(int) + 320, 0, 639), np.clip(np.floor(xy[:, 0] / CELL).astype(int) + 320, 0, 639)), 1)
            st = np.asarray(m.state) == 1; free = np.zeros(now.shape, bool); o_ = np.round(np.asarray(m.grid_origin) / CELL).astype(int); jy, jx = np.nonzero(st); jy, jx = jy + o_[1] + 320, jx + o_[0] + 320; g_ = (jy >= 0) & (jy < 640) & (jx >= 0) & (jx < 640); free[jy[g_], jx[g_]] = True
            hit = (img >= 2) & free; new = {}
            for iy, ix in zip(*np.nonzero(hit)):
                new[(iy, ix)] = streak.get((iy, ix), 0) + 1
            for q, n in new.items():
                if n >= 2:
                    c = np.array([q[1] - 320, q[0] - 320]) * CELL; r = float(np.linalg.norm(c - eye))
                    if r < 3.5: unreg.append((seed, round(t, 1), n, *np.round(c, 2), round(r, 2), round(min(np.linalg.norm(c - p) for p in f["people"]), 2)))
            streak = new
    a = np.array(rows, float); seen = a[:, 4] < 0.6
    print(f"{scene} legs {legs}: person scans {len(a)}, within 4 m; tracked {seen.mean():.2f}, error of the place p50 {np.median(a[seen,4]):.2f} p95 {np.quantile(a[seen,4],.95):.2f} p99 {np.quantile(a[seen,4],.99):.2f}; of the velocity p50 {np.nanmedian(a[seen,7]):.2f} p95 {np.nanquantile(a[seen,7],.95):.2f}; hull mostly open {(a[:,6]>0.6).sum()} scans")
    print("  open events", len(events)); [print("    ", *e) for e in events[:25]]
    print("  false tracks", len(false)); [print("    ", k, e) for k, e in list(false.items())[:15]]
    u = sorted(unreg, key=lambda x: -x[2]); print("  static columns hit twice or more in 2+ scans in a row and still FREE:", len({(x[0], x[3], x[4]) for x in u}), "longest", u[:8])
