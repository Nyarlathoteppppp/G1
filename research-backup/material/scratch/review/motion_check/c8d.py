"""Finding 8: rate over random posts (any direction, 0.42 to 0.75 m), robot that stands nearly still (2 mm, 3 mm, 0.2 deg) with 1 cm range noise."""
import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review/motion_check")
from c8b import *
F = [(0.23, 0.08, 0.165), (0.23, -0.08, 0.165), (0.02, 0.06, 0.19), (0.02, -0.06, 0.19), (-0.10, 0.0, 0.21)]
def gap(yaw, x, y, s):
    c, k = np.cos(yaw), np.sin(yaw); out = np.inf
    for fx, fy, r in F:
        p = np.array([c * fx - k * fy, k * fx + c * fy]); d = np.maximum(np.abs(p - [x, y]) - s / 2, 0); out = min(out, float(np.hypot(*d)) - r)
    return out
n, seed, t0 = int(sys.argv[1]), int(sys.argv[2]), time.time()
rng, tab, k = np.random.default_rng(seed), {}, 0
while k < n and time.time() - t0 < 265:
    a, d, s = rng.uniform(-np.pi, np.pi), rng.uniform(0.42, 0.75), float(rng.choice([0.1, 0.2, 0.4]))
    x, y = d * np.cos(a), d * np.sin(a); y0, y1 = rng.uniform(-np.pi, np.pi, 2)
    if gap(y0, x, y, s) < 0.05 or gap(y1, x, y, s) < 0.05: continue
    k += 1; sc = scene(x, y, s, s)
    for name, old in (("new", False), ("old", True)):
        tab.setdefault(name, []).append(run(sc, (0, 0, y0), y1, 60.0, old=old, sway=0.2, seed=k, noise=0.01))
for name, rs in tab.items(): print(name, {m: sum(r[0] == m for r in rs) for m in ("arrived", "failed", "hangs")}, "median time of arrivals", round(float(np.median([r[1] for r in rs if r[0] == "arrived"])), 1))
for name, rs in tab.items():
    for i, r in enumerate(rs):
        if r[0] != "arrived": print("  ", name, "case", i + 1, r[0], f"{r[1]:.0f} s", "pose", np.round(r[3], 2).tolist(), "planned", np.round(r[4].command, 2).tolist(), "mode", r[4].mode.value, r[4].note, "blocked share", round(r[2], 2))
print("cases", k, f"{time.time() - t0:.0f} s, load {__import__('os').getloadavg()[0]:.1f}")
