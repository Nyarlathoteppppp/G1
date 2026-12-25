"""Why does A* return [] on a real single-station cloud? Public office sample; random start/goal pairs on supported floor cells."""
import sys, time
sys.path.insert(0, "/home/user/G1/fusion")
import numpy as np
from scipy.ndimage import label
from edge_plan import grid_from_points
from planner import clearance, astar, STEP
P = np.load("/home/user/G1/examples/office.npz")["lidar_xyz_mm"].astype(np.float32) / 1000
b = (-4000, -4000, 4000, 4000)
G = np.array([list(l) for l in grid_from_points(P, "x", b)["ground"]]) == "1"
D = clearance(G)
rng = np.random.default_rng(3)
cells = np.argwhere(G)
for r in (150, 200, 300):
    lab, n = label(D >= r)
    A = cells[rng.integers(len(cells), size=200000)]; B = cells[rng.integers(len(cells), size=200000)]
    d = np.linalg.norm((A - B) * .05, axis=1); q = (d > 1) & (d < 4); A, B = A[q], B[q]
    a_ok, b_ok = D[tuple(A.T)] >= r, D[tuple(B.T)] >= r
    same = a_ok & b_ok & (lab[tuple(A.T)] == lab[tuple(B.T)])
    print(f"r={r} mm: pairs {len(A)}, endpoint lacks clearance {np.mean(~(a_ok & b_ok)):.1%}, both endpoints fine but disconnected {np.mean(a_ok & b_ok & ~same):.1%}, solvable {np.mean(same):.1%}")
# single stray return in an otherwise perfect floor
g = np.ones((41, 41), bool); g[20, 20] = False
for r in (150, 200, 300): print(f"one blocked 5 cm cell removes {int((g & (clearance(g) < r))[8:-8, 8:-8].sum())} centre cells at r={r} mm (away from the border)")
# noisy but perfectly flat floor: how often does a single z>3 cm sample block a cell?
from math import erf, sqrt
print("P(cell blocked by floor noise alone) for n returns per 5 cm cell, sigma_z:")
for sg in (.008, .010, .012, .015, .02):
    p = .5 * (1 - erf(.03 / sg / sqrt(2)))
    print(f"  sigma {1e3*sg:.0f} mm: " + ", ".join(f"n={n}: {1-(1-p)**n:.2%}" for n in (4, 8, 20, 100)))
for n in (400, 800):
    g = np.ones((n, n), bool); g[n//2, : n - 20] = False
    dist = clearance(g); t = time.perf_counter(); p = astar(dist, 300, (n//4, 20), (3*n//4, 20)); print(f"A* on {n}x{n} cells ({n*STEP/1000:.0f} m square), forced detour: {len(p)-1} steps, {time.perf_counter()-t:.2f} s; clearance {(lambda s: (clearance(g), time.perf_counter()-s)[1])(time.perf_counter()):.2f} s")
