"""hug.py RUNS GAP..: the robot comes round the end of a wall; somebody walks along another wall that it has not seen before, `gap` between his hull and the wall."""
import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review3/tracker/p")
from probe import *
from false1 import gait
from duo import hull_open

def one(seed, gap, legs=False, verbose=False):
    rng = np.random.default_rng(7000 + seed); ox, oy, wy = rng.uniform(0.9, 1.6), rng.uniform(0.45, 0.8), rng.uniform(1.6, 2.8); v = rng.choice([0.5, 0.8, 1.1]) * rng.choice([-1, 1]); rv = rng.uniform(0.3, 0.6)
    w = World().floor(-4, -5, 9, 6).wall(-4, -4, 9, -4).box(ox - 0.06, oy, 0, ox + 0.06, 5.0, 2.5).box(ox + 0.06, wy, 0, 8.5, wy + 0.12, 2.5)
    y = wy - 0.22 - gap; t0 = rng.uniform(1.0, 3.0); x0 = ox + rng.uniform(0.6, 1.2) if v > 0 else ox + rng.uniform(2.6, 4.0); L = 3.2 if v > 0 else x0 - ox - 0.5
    who = Path((0, x0, y), (t0, x0, y), (t0 + L / abs(v), x0 + np.sign(v) * L, y), legs=legs); first = None; out = []
    for f in simulate(w, [who], min(t0 + L / abs(v), 8.0), gait(lambda t: np.array([rv * max(0.0, t - 1.0), 0.0, 0.0]), 1.0), seed=seed):
        p = f["people"][0]; n = int((f["who"] == 0).sum()); r = float(np.linalg.norm(p - f["eye"][:2]))
        if first is None and n >= 40: first = f["t"]
        if first is None or f["t"] < t0 + 0.6 or f["t"] - first < 0.8 or n < 30 or r > 4: continue
        k = min((k for k in f["m"].tracks if counted(k)), key=lambda k: np.linalg.norm(k.position - p), default=None)
        if k is None or np.linalg.norm(k.position - p) > 0.8: out.append((f["t"], np.nan, np.nan, np.nan, np.nan, r)); continue
        e, dv = k.position - p, k.velocity - f["vel"][0]; out.append((f["t"], e[1], dv[1], np.linalg.norm(e), k.radius, r))
    return np.array(out, float).reshape(-1, 6), dict(v=float(v), ox=round(ox, 2), oy=round(oy, 2), wy=round(wy, 2), robot=round(rv, 2))

if __name__ == "__main__":
    N = int(sys.argv[1]); gaps = [float(a) for a in sys.argv[2:] if a[0].isdigit()]
    for g in gaps:
        R = [one(s, g, "legs" in sys.argv) for s in range(N)]; a = np.concatenate([r[0] for r in R]); ok = np.isfinite(a[:, 1])
        pulled = [s for s, r in enumerate(R) if (np.abs(r[0][:, 1]) > 0.2).sum() >= 2]; flip = [s for s, r in enumerate(R) if (np.abs(r[0][:, 2]) > 0.6).sum() >= 2]
        print(f"gap {g:.2f}: {N} runs, {len(a)} scans; towards the wall p95 {np.nanquantile(a[:,1],.95):.2f} max {np.nanmax(a[:,1]):.2f} m; false speed across the wall p95 {np.nanquantile(np.abs(a[:,2]),.95):.2f} max {np.nanmax(np.abs(a[:,2])):.2f} m/s; radius max {np.nanmax(a[:,4]):.2f}; no track {(~ok).sum()}; runs with >0.2 m aside {len(pulled)} {pulled}, with >0.6 m/s across for 2+ scans {len(flip)} {flip}", flush=True)
