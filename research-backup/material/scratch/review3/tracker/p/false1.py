"""false1.py SCENE GAIT ERR SEEDS..: static rooms, the robot walks a route and turns. Tracks that the navigator would take for people, and what the map loses because of them."""
import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review3/tracker/p")
from probe import *
from realtime.simulation.world import office

def clutter():
    w = World(name="clutter").floor(-3, -5, 11, 5).wall(-3, -5, 11, -5).wall(-3, 5, 11, 5).wall(-3, -5, -3, 5).wall(11, -5, 11, 5)
    rng = np.random.default_rng(5)
    for k in range(9):
        x, y = rng.uniform(1, 10), rng.choice([-1, 1]) * rng.uniform(1.0, 3.5); w.cylinder(x, y, 0, rng.choice([0.03, 0.15, 0.25]), rng.choice([1.1, 2.5]))
    for k in range(7):
        x, y = rng.uniform(1, 10), rng.choice([-1, 1]) * rng.uniform(1.2, 4.0); a, b, h = rng.uniform(0.2, 0.6), rng.uniform(0.2, 0.6), rng.choice([0.5, 0.9, 1.8]); w.box(x - a / 2, y - b / 2, 0, x + a / 2, y + b / 2, h)
    for x, y in ((3.0, 2.0), (6.5, -2.2)):
        w.box(x - .8, y - .4, 0.70, x + .8, y + .4, 0.74)
        for sx in (-1, 1):
            for sy in (-1, 1): w.box(x + sx * .74 - .02, y + sy * .34 - .02, 0, x + sx * .74 + .02, y + sy * .34 + .02, 0.70)
    return w

def route(pts, speed=0.5, turn=0.7, wait=2.0):
    """turn on the spot, then walk straight, from point to point"""
    pts = np.array(pts, float); K = [(0.0, *pts[0], 0.0), (wait, *pts[0], 0.0)]; yaw = 0.0
    for a, b in zip(pts[:-1], pts[1:]):
        h = np.arctan2(*(b - a)[::-1]); h = yaw + (h - yaw + np.pi) % (2 * np.pi) - np.pi
        t = K[-1][0] + max(abs(h - yaw) / turn, 0.05); K.append((t, *a, h)); yaw = h; K.append((t + np.linalg.norm(b - a) / speed, *b, h))
    K = np.array(K); return (lambda t: np.array([np.interp(t, K[:, 0], K[:, i]) for i in (1, 2, 3)])), K[-1, 0]

def gait(move, wait=2.0):
    def f(t):
        x, y, a = move(t); g = np.clip(t - wait, 0, 1); w = np.pi * 1.8 * t; s = 0.02 * g * np.sin(w)
        return np.array([x - s * np.sin(a), y + s * np.cos(a), a + 0.05 * g * np.sin(w), 0.015 * g * np.sin(2 * w), 0.02 * g * np.sin(w + 0.5), 0.02 * g * np.sin(2 * w + 1)])
    return f

ROUTES = {"office": (office, [(0, 0), (2.4, 0), (2.4, -0.4), (5.2, -0.45), (5.2, 0.4), (7.6, 0.4), (9.9, 0.0), (9.9, 2.2), (11.3, 2.4)]), "clutter": (clutter, [(0, 0), (3.5, 0), (4.5, 0.6), (4.5, -0.6), (7.5, 0), (9.5, 0), (5, 0)])}
if __name__ == "__main__":
    scene, walk, err = sys.argv[1], sys.argv[2] == "gait", float(sys.argv[3]); make, pts = ROUTES[scene]; total = 0; bad = 0; ids = {}; lost = []
    for seed in [int(x) for x in sys.argv[4:]]:
        mv, T = route(pts); mv = gait(mv) if walk else mv; rng = np.random.default_rng(100 + seed)
        ph = rng.uniform(0, 6.28, 6); E = lambda t: (err * np.sin(2.3 * t + ph[0]), err * np.sin(3.1 * t + ph[1]), 0.2 * err * np.sin(2.7 * t + ph[2]))
        prev = None
        for f in simulate(make(), [], T, mv, seed=seed, error=E if err else None):
            if f["t"] < 1.0: continue
            total += 1; b = [k for k in f["m"].tracks if counted(k)]; now = mask(f["m"])
            if b: bad += 1
            for k in b:
                e = ids.setdefault((seed, k.id), dict(t=f["t"], n=0, v=0, p=np.round(k.position, 2).tolist(), robot=np.round(f["foot"][:2], 2).tolist(), r=round(k.radius, 2), hits=0, walks=False))
                e["n"] += 1; e["v"] = max(e["v"], round(float(np.linalg.norm(k.velocity)), 2)); e["hits"] = k.hits; e["walks"] |= HAS_WALKS and k.walks; e["d"] = round(float(np.linalg.norm(k.position - f["foot"][:2])), 2)
    print(f"{scene} {'gait' if walk else 'glide'} err {err}: {total} scans, {bad} with false people, {len(ids)} false people, of these known to walk {sum(e['walks'] for e in ids.values())}")
    for k, e in sorted(ids.items(), key=lambda q: -q[1]["n"])[:14]: print("   ", k, e)
