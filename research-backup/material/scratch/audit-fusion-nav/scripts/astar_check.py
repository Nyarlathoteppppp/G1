"""Check planner.py: optimality against brute force, exact clearance, path-length bias, turn count, margins."""
import sys, heapq, time
sys.path.insert(0, "/home/user/G1/fusion")
import numpy as np
from planner import astar, clearance, STEP

def brute(distance, radius, start, goal):
    """Two-stage reference: BFS shortest step count, then exact max-min clearance over all shortest paths (DP on layers)."""
    h, w = distance.shape
    ok = distance >= radius
    if not ok[start] or not ok[goal]: return None
    def bfs(src):
        d = np.full((h, w), -1); d[src] = 0; q = [src]
        for p in q:
            for a, b in ((1,0),(-1,0),(0,1),(0,-1)):
                r = p[0]+a, p[1]+b
                if 0 <= r[0] < h and 0 <= r[1] < w and ok[r] and d[r] < 0:
                    d[r] = d[p]+1; q.append(r)
        return d, q
    ds, order = bfs(start)
    if ds[goal] < 0: return None
    dg, _ = bfs(goal)
    n = ds[goal]
    best = {start: distance[start]}
    for p in order:
        if p not in best or ds[p] + dg[p] != n: continue
        for a, b in ((1,0),(-1,0),(0,1),(0,-1)):
            r = p[0]+a, p[1]+b
            if 0 <= r[0] < h and 0 <= r[1] < w and ok[r] and ds[r] == ds[p]+1 and dg[r] >= 0 and ds[r]+dg[r] == n:
                v = min(best[p], distance[r])
                if v > best.get(r, -1): best[r] = v
    return int(n), float(best[goal])

rng = np.random.default_rng(0)
bad = n_ok = n_none = 0
for t in range(3000):
    h, w = rng.integers(4, 26, 2)
    g = rng.random((h, w)) > rng.choice([.05, .15, .3])
    dist = clearance(g)
    s = tuple(int(v) for v in (rng.integers(h), rng.integers(w))); e = tuple(int(v) for v in (rng.integers(h), rng.integers(w)))
    r = rng.choice([25, 50, 75, 100])
    p = astar(dist, r, s, e); b = brute(dist, r, s, e)
    if b is None:
        n_none += 1; bad += bool(p)
    else:
        n_ok += 1
        got = (len(p)-1, min(dist[q] for q in p)) if p else None
        bad += got != b
print(f"B1 A* vs brute force lexicographic (steps, max-min clearance): solvable {n_ok}, unsolvable {n_none}, mismatches {bad}")

# clearance: exact distance from a cell centre to the closest blocked cell rectangle or the map border
worst = 0; cnt = 0
for t in range(300):
    h, w = rng.integers(3, 20, 2)
    g = rng.random((h, w)) > .2
    d = clearance(g)
    for i in range(h):
        for j in range(w):
            if not g[i, j]:
                assert d[i, j] == 0; continue
            bi, bj = np.nonzero(~g)
            dy = np.maximum(np.abs(bi - i) - .5, 0); dx = np.maximum(np.abs(bj - j) - .5, 0)
            cand = [i + .5, j + .5, h - i - .5, w - j - .5]
            if len(bi): cand.append(np.sqrt(dx*dx + dy*dy).min())
            worst = max(worst, abs(min(cand) * STEP - d[i, j])); cnt += 1
print(f"B2 clearance vs exact centre-to-rectangle distance: cells {cnt}, max abs diff {worst:.3e} mm")

# length bias and number of heading changes in free space
print("B3 empty 10x10 m floor, radius 300 mm: manhattan length vs euclid, 90-degree turns")
g = np.ones((200, 200), bool); dist = clearance(g)
for a, b in (((20, 20), (20, 180)), ((20, 20), (100, 180)), ((20, 20), (180, 180))):
    t0 = time.perf_counter(); p = np.array(astar(dist, 300, a, b)); dt = time.perf_counter() - t0
    d = np.diff(p, axis=0); turns = int((d[1:] != d[:-1]).any(1).sum())
    L = (len(p)-1)*STEP/1000; E = np.hypot(b[0]-a[0], b[1]-a[1])*STEP/1000
    print(f"   {a}->{b}: path {L:.2f} m, straight {E:.2f} m, ratio {L/E:.3f}, turns {turns}, {1e3*dt:.0f} ms")

# Strictly length-first cost: gives up arbitrary clearance to save one 5 cm step
g = np.ones((60, 120), bool); g[25:36, 40:80] = False   # an island; two ways round
g[:18, 40:80] = False                                   # narrow gap below: rows 18..24 (7 cells = 35 cm)
dist = clearance(g)
for r in (150, 300):
    p = astar(dist, r, (22, 5), (22, 115))
    if p:
        m = min(dist[q] for q in p); print(f"B4 radius {r} mm: steps {len(p)-1}, min clearance {m:.0f} mm, passes narrow gap {any(18<=q[0]<=24 and 40<=q[1]<80 for q in p)}")
# how much longer is the roomy detour?
wide = g.copy(); wide[18:25, 40:80] = False
p2 = astar(clearance(wide), 150, (22, 5), (22, 115)); d2 = clearance(wide)
print(f"   roomy detour: steps {len(p2)-1}, min clearance {min(d2[q] for q in p2):.0f} mm")
