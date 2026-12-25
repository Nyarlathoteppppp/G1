import sys, time
sys.path.insert(0, "/home/user/G1/fusion")
import numpy as np
from scipy.ndimage import label
from planner import clearance, astar, STEP
D = "/tmp/claude-0/s/952302915169/scratchpad/audit-lidar/out/gt1114_d0/"
P = np.load(D + "mobile.npy", mmap_mode="r", allow_pickle=False)[:, :3].astype(np.float32)
T = np.loadtxt(D + "trajectory.csv", delimiter=",", skiprows=1); xy = T[:, 2:4]
b = (-18000, -37000, 19000, 4000); w, h = 740, 820
m = np.all((P[:, :2]*1000 >= b[:2]) & (P[:, :2]*1000 < b[2:]), 1); Q = P[m]; c = np.floor((Q[:, :2].astype(float)*1000 - b[:2])/STEP).astype(int); pos = c[:, 1]*w + c[:, 0]; z = Q[:, 2]
free = (np.bincount(pos[(z > .15) & (z <= 1.9)], minlength=h*w) == 0).reshape(h, w)
t = time.perf_counter(); dist = clearance(free); t1 = time.perf_counter() - t
ok = dist >= 300; lab, _ = label(ok); tc = np.floor((xy*1000 - b[:2])/STEP).astype(int)
big = np.bincount(lab.ravel())[1:].argmax() + 1
good = [i for i in range(len(xy)) if lab[tc[i, 1], tc[i, 0]] == big]
best = None
for a in good[::200]:
    for e in good[::200]:
        d = np.linalg.norm(xy[a]-xy[e])
        if best is None or d > best[0]: best = (d, a, e)
d, a, e = best; s, g = (int(tc[a, 1]), int(tc[a, 0])), (int(tc[e, 1]), int(tc[e, 0]))
t = time.perf_counter(); p = astar(dist, 300, s, g); dt = time.perf_counter() - t
q = np.array(p); dd = np.diff(q, axis=0); turns = int((dd[1:] != dd[:-1]).any(1).sum())
print(f"real map {w}x{h}: clearance {1e3*t1:.0f} ms, A* {dt:.2f} s, straight {d:.1f} m, path {(len(p)-1)*.05:.2f} m, 90-degree turns {turns}, min clearance {min(dist[x] for x in p):.0f} mm (radius 300)")
# shortest any-angle length for comparison: 16-neighbour Dijkstra
import heapq
N = [(1,0,1),(0,1,1),(-1,0,1),(0,-1,1)] + [(a,b_,2**.5) for a in (1,-1) for b_ in (1,-1)] + [(a*x,b_*y,5**.5) for a in (1,-1) for b_ in (1,-1) for x,y in ((1,2),(2,1))]
D2 = np.full((h, w), np.inf); D2[s] = 0; H = [(0, s)]
while H:
    c0, u = heapq.heappop(H)
    if u == g: break
    if c0 > D2[u]: continue
    for a_, b_, k in N:
        v = u[0]+a_, u[1]+b_
        if 0 <= v[0] < h and 0 <= v[1] < w and ok[v] and c0+k < D2[v]: D2[v] = c0+k; heapq.heappush(H, (c0+k, v))
print(f"16-neighbour shortest {D2[g]*.05:.2f} m -> four-neighbour path is {(len(p)-1)/D2[g]:.3f}x longer")
