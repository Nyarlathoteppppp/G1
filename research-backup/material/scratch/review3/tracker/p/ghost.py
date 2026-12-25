"""ghost.py SEED T0 T1 X Y [scene]: the run of mix.py with this seed, the tracks and what is around (X, Y)"""
import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review3/tracker/p")
from probe import *
from mix import stroll
from false1 import ROUTES, route, gait
seed, t0, t1, cx, cy = int(sys.argv[1]), *[float(a) for a in sys.argv[2:6]]; scene = sys.argv[6] if len(sys.argv) > 6 else "clutter"
make, pts = ROUTES[scene]; box = (0.5, -3.3, 10.0, 3.3); mv, T = route(pts); mv = gait(mv); W = make(); rng = np.random.default_rng(1000 + seed); ppl = [stroll(W, rng, T, box) for _ in range(3)]
c0 = np.array([cx, cy])
print("things near", [(o.shape, np.round(o.center, 2).tolist(), np.round(o.size, 2).tolist()) for o in W.items if o.label not in ("wall", "floor") and np.linalg.norm(np.array(o.center[:2]) - c0) < 1.2])
for f in simulate(W, ppl, t1, mv, seed=seed):
    if f["t"] < t0: continue
    m = f["m"]; dyn = np.zeros(len(f["xyz"]), bool); dyn[m.dynamic_index] = True; s = (f["who"] < 0) & (np.linalg.norm(f["xyz"][:, :2] - c0, axis=1) < 0.7) & (f["xyz"][:, 2] > 0.12) & (f["xyz"][:, 2] < 1.4)
    q = centres(mask(m)); near = int((np.linalg.norm(q - c0, axis=1) < 0.5).sum())
    ks = [(k.id, k.hits, k.walks if HAS_WALKS else "", np.round(k.position, 2).tolist(), np.round(k.velocity, 2).tolist(), round(k.radius, 2), round(f["t"] - k.t, 1)) for k in m.tracks if np.linalg.norm(k.position - c0) < 2.0]
    print(f"{f['t']:.1f} robot {np.round(f['foot'][:2], 2)} people {[np.round(p, 2).tolist() + [int((f['who'] == i).sum())] for i, p in enumerate(f['people']) if np.linalg.norm(p - c0) < 2.5]} | static returns within .7 m {s.sum()} of them moving {(s & dyn).sum()} obstacle cells within .5 m {near} | tracks {ks}")
