"""Head-on people on a platform with a drop on one or both sides, beside unknown floor, or in a corridor: true clearance of the footprint. ledge.py KIND RUNS [key=value]"""
import sys, numpy as np
sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review3/planner/x")
import lab as L
kind, runs = sys.argv[1], int(sys.argv[2]); args = sys.argv[3:]
def conf():
    c = L.NavigatorConfig()
    for a in args:
        k, v = a.split("="); setattr(c.local, k, float(v))
    return c
def hall(w):
    v = {"drop": 3, "unknown": 0, "wall": 2}[kind]
    h = L.Hall((-6.0, -8.0, 16.0, 8.0), boxes=[(-6.0, -8.0, 16.0, -w, v), (-6.0, w, 16.0, 8.0, v)])
    if v == 0:
        d = L._core.distance_transform((h.state == 0).astype(np.uint8)); h.esdf_unknown = np.maximum(0, (d - 0.5) * L.E.CELL)
    return h
rows = []
for k in range(runs):
    rng = np.random.default_rng([k, 11]); w = rng.uniform(0.8, 1.3); h = hall(w); y0, a, v = rng.uniform(-0.45, 0.45), rng.uniform(-0.05, 0.05), rng.uniform(0.7, 1.4)
    start = 0.6 + rng.uniform(5.0, 9.0) * 1.0
    r = L.go(h, [L.line((start + 1.5, y0), (-1, np.tan(a)), v)], (0.0, 0.0, 0.0), (9.0, 0.0), max_time=45.0, config=conf, seed=k)
    low = r["static"]
    if kind == "unknown":
        real, h.esdf = h.esdf, h.esdf_unknown.astype(np.float32); c = conf().local
        q = r["q"]; cs, sn = np.cos(q[:, 2]), np.sin(q[:, 2]); m = np.full(len(q), np.inf)
        for d in c.footprint:
            px, py = q[:, 0] + cs * d.x - sn * d.y, q[:, 1] + sn * d.x + cs * d.y
            i, j = np.floor((px - h.origin[0]) / 0.05).astype(int), np.floor((py - h.origin[1]) / 0.05).astype(int); m = np.minimum(m, h.esdf[j, i] - d.r)
        low = float(m.min())
    rows.append((low, r["gap_m"], r["took"], r["mode"] == "arrived", w, y0, v))
    if low < 0.03 or r["gap_m"] < 0: print(f"  seed {k}: half width {w:.2f} person at {y0:.2f} speed {v:.2f} angle {a:.2f}: clearance {low:.3f} gap to the person {r['gap_m']:.2f} {r['mode']} {r['took']}")
x = np.array(rows, float); print(f"{kind}: {runs} runs, arrived {int(x[:, 3].sum())}, clearance min {x[:, 0].min():.3f} p10 {np.percentile(x[:, 0], 10):.3f} median {np.median(x[:, 0]):.3f}; below 0: {(x[:, 0] < 0).sum()}, below 0.03: {(x[:, 0] < 0.03).sum()}; contacts with the person {(x[:, 1] < 0).sum()}, gap p10 {np.percentile(x[:, 1], 10):.2f}; time median {np.median(x[:, 2]):.1f}")
