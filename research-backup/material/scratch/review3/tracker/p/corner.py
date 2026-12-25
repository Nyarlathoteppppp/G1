"""corner.py N [-v seed kind]: the robot passes the end of a wall. Behind it somebody walks along another wall, `gap` beside it. Everything there is seen for the first time."""
import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review3/tracker/p")
from probe import *
from false1 import gait
from duo import hull_open

def case(rng, wall=True):
    ox, oy = rng.uniform(0.9, 1.6), rng.uniform(0.45, 0.8); wy = rng.uniform(1.9, 3.0); gap = rng.uniform(0.05, 0.25); v = rng.choice([0.5, 0.8, 1.1]) * rng.choice([-1, 1]); rv = rng.uniform(0.3, 0.6)
    w = World().floor(-4, -5, 8, 6).wall(-4, -4, 8, -4).box(ox - 0.06, oy, 0, ox + 0.06, 5.0, 2.5)
    if wall: w.box(ox + 0.06, wy, 0, 7.5, wy + 0.12, 2.5)
    y = wy - 0.22 - gap; t0 = rng.uniform(1.5, 3.5); x0 = rng.uniform(ox + 0.5, ox + 1.2) if v > 0 else rng.uniform(ox + 2.2, ox + 3.6); T = 7.0
    end = 2.0 if v > 0 else 1.0
    who = Path((0, x0, y), (t0, x0, y), (t0 + 3.0, x0 + 3.0 * v if v > 0 else max(x0 + 3.0 * v, ox + 0.4), y), radius=0.22)
    move = gait(lambda t: np.array([rv * max(0.0, t - 1.0), 0.0, 0.0]), 1.0)
    return w, who, move, T, dict(ox=round(ox, 2), oy=round(oy, 2), wall=round(wy, 2), gap=round(gap, 2), v=v, robot=round(rv, 2))

def run(seed, wall, verbose=False):
    rng = np.random.default_rng(seed); w, who, move, T, info = case(rng, wall); out = []; first = None
    for f in simulate(w, [who], T, move, seed=seed):
        m, p = f["m"], f["people"][0]; n = int((f["who"] == 0).sum()); r = float(np.linalg.norm(p - f["eye"][:2]))
        dyn = np.zeros(len(f["xyz"]), bool); dyn[m.dynamic_index] = True; others = dyn & (f["who"] != 0) & (np.linalg.norm(f["xyz"][:, :2] - p, axis=1) < 1.2)
        k = min((k for k in m.tracks if counted(k)), key=lambda k: np.linalg.norm(k.position - p), default=None)
        if first is None and n >= 30: first = f["t"]
        if verbose and n: print(f"   {f['t']:.1f} robot x {f['foot'][0]:.2f} person {np.round(p, 2)} v {f['vel'][0][0]:.2f} returns {n} moving {(dyn & (f['who'] == 0)).sum()} + {others.sum()} of the wall |", [(q.id, q.hits, q.walks if HAS_WALKS else '', np.round(q.position - p, 2).tolist(), np.round(q.velocity, 2).tolist(), round(q.radius, 2)) for q in m.tracks], "open", round(hull_open(f, 0), 2))
        if first is None or n < 30 or f["t"] - first < 0.35 or r > 4.0: continue
        if k is None or np.linalg.norm(k.position - p) > 0.8: out.append((np.nan, np.nan, others.sum(), k is None)); continue
        e = k.position - p; out.append((float(np.linalg.norm(e)), float(np.linalg.norm(k.velocity - f["vel"][0])), int(others.sum()), 0))
    return np.array(out, float).reshape(-1, 4), info

if __name__ == "__main__":
    if "-v" in sys.argv: run(int(sys.argv[1]), "nowall" not in sys.argv, True); sys.exit()
    N = int(sys.argv[1])
    for wall in (True, False):
        A = [run(s, wall) for s in range(N)]; a = np.concatenate([x[0] for x in A]); ok = np.isfinite(a[:, 0])
        print(f"wall {wall}: {len(a)} scans, no track near him {(~ok).sum()}; place p50 {np.nanmedian(a[:,0]):.3f} p95 {np.nanquantile(a[:,0],.95):.3f} max {np.nanmax(a[:,0]):.2f}; velocity p50 {np.nanmedian(a[:,1]):.2f} p90 {np.nanquantile(a[:,1],.9):.2f} p95 {np.nanquantile(a[:,1],.95):.2f} max {np.nanmax(a[:,1]):.2f}; returns of other things taken for him: mean {a[:,2].mean():.1f} max {a[:,2].max():.0f}")
        worst = sorted([(np.nanmax(x[0][:, 0]) if len(x[0]) and np.isfinite(x[0][:, 0]).any() else 0, s, x[1]) for s, x in enumerate(A)], key=lambda q: -q[0])[:4]
        for q in worst: print("    worst place", round(q[0], 2), "seed", q[1], q[2])
