"""stuck.py KIND N [first]: somebody passes a pillar (or two) and is gone. How long does his track live on at the pillar, and is it still called walking?"""
import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review3/tracker/p")
from probe import *
from false1 import gait

def case(kind, rng):
    W = World().floor(-5, -6, 9, 6).wall(-5, -6, 9, -6).wall(-5, 6, 9, 6); r = rng.uniform(0.12, 0.3); x = rng.uniform(1.5, 3.0); y = rng.uniform(-0.6, 0.6); W.cylinder(x, y, 0, r, 2.5)
    v = rng.choice([0.6, 0.9, 1.2]); s = rng.choice([-1, 1]); gap = rng.uniform(0.03, 0.35); T0 = 1.5
    if kind == "two": W.cylinder(x + rng.uniform(-0.3, 0.3), y - s * (2 * r + rng.uniform(0.0, 0.25)), 0, r, 2.5)
    if kind == "table":
        W.items.pop(); W.box(x - 0.4, y - 0.7, 0.70, x + 0.4, y + 0.7, 0.74)
        for a in (-1, 1):
            for b in (-1, 1): W.box(x + a * .36 - .025, y + b * .66 - .025, 0, x + a * .36 + .025, y + b * .66 + .025, 0.70)
        r = 0.4
    if kind in ("hides", "two"):                        # goes behind the pillar and stays in its shadow
        d = np.array([x, y]); u = d / np.linalg.norm(d); h = d + u * (r + 0.22 + gap); a = h + np.array([-u[1], u[0]]) * s * 2.2
        who = Path((0, *a), (T0, *a), (T0 + 2.2 / v, *h))
    else:                                               # passes on the robot's side, or behind, and leaves through a door far away
        side = rng.choice([-1, 1]); xx = x + side * (r + 0.22 + gap); a = np.array([xx, y + s * 2.4]); b = np.array([xx, y - s * 3.8]); who = Path((0, *a), (T0, *a), (T0 + 6.2 / v, *b), (T0 + 6.2 / v + 0.01, 30.0, 30.0))
    vx = rng.uniform(-0.1, 0.35); return W, who, (gait(lambda t: np.array([vx * max(0.0, t - 1), 0.0, 0.0]), 1.0)), dict(r=round(r, 2), pillar=(round(x, 2), round(y, 2)), v=float(v), gap=round(gap, 2), robot=round(vx, 2))

def one(kind, seed, verbose=False, T=11.0):
    rng = np.random.default_rng(3000 + seed); W, who, mv, info = case(kind, rng); ghost = {}; lost = []
    for f in simulate(W, [who], T, mv, seed=seed):
        n = int((f["who"] == 0).sum()); p = f["people"][0]; tr = [k for k in f["m"].tracks if counted(k)]
        if verbose and f["t"] > 2: print(f"  {f['t']:.1f} person {np.round(p, 2)} returns {n} moving {f['st'].dynamic_points} |", [(k.id, k.hits, k.walks if HAS_WALKS else '', np.round(k.position, 2).tolist(), np.round(k.velocity, 2).tolist(), round(k.radius, 2), round(f['t'] - k.t, 1)) for k in f["m"].tracks])
        for k in tr:
            if n < 5 or np.linalg.norm(k.position - p) > 0.6: ghost.setdefault(k.id, []).append((f["t"], *k.position, float(np.linalg.norm(k.velocity)), HAS_WALKS and k.walks))
    longest = max(((len(g) * 0.1, i, round(g[0][0], 1), np.round(g[-1][1:3], 2).tolist(), round(max(q[3] for q in g), 2)) for i, g in ghost.items()), default=(0.0,))
    return longest, info

if __name__ == "__main__":
    kind, N = sys.argv[1], int(sys.argv[2]); first = int(sys.argv[3]) if len(sys.argv) > 3 and sys.argv[3].isdigit() else 0
    if "-v" in sys.argv: print(one(kind, N, True)); sys.exit()
    R = [(one(kind, s), s) for s in range(first, first + N)]; L = np.array([r[0][0][0] for r in R])
    print(f"{kind}: {N} runs; track without a person p50 {np.median(L):.1f} p90 {np.quantile(L,.9):.1f} max {L.max():.1f} s; longer than 1 s in {(L > 1.05).sum()}, than 2 s in {(L > 2.05).sum()}, than 4 s in {(L > 4.05).sum()}")
    for (g, info), s in sorted(R, key=lambda q: -q[0][0][0])[:4]: print("    seed", s, g, info)
