"""I4: how often the last turn hangs, against the distance between the centre of the robot and a straight front (shelf, wall) or a post."""
import sys, time
import numpy as np
sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review/motion")
import exp_i as e

def shelf(d, half):
    """Straight front at x = d, `half` wide to both sides, 0.4 m deep."""
    st = np.ones((e.N, e.N), np.uint8)
    g = e.ORIGIN + (np.arange(e.N)[:, None] + 0.5) * e.CELL
    X, Y = np.meshgrid(g[:, 0], g[:, 1])
    h = e.CELL / 2 - 1e-9
    st[(X >= d - h) & (X <= d + 0.4 + h) & (np.abs(Y) <= half + h)] = 2
    y = np.arange(-half, half + 1e-9, 0.02)
    f = np.concatenate([np.column_stack([np.full_like(y, d), y])] + [np.column_stack([d + 0.02 * np.arange(20), np.full(20, k * half)]) for k in (-1, 1)])
    return st, np.concatenate([np.column_stack([f, np.full(len(f), z)]) for z in np.arange(0.2, 1.4, 0.1)]), (d, -half, d + 0.4, half)

rng, n, t0 = np.random.default_rng(int(sys.argv[1])), int(sys.argv[2]), time.time()
for half in (0.1, 1.0):
    for d in (0.42, 0.43, 0.44, 0.45, 0.46, 0.47, 0.48, 0.50, 0.55):
        out = {False: [], True: []}
        for _ in range(n):
            a, b = rng.uniform(0.6, 1.6), -rng.uniform(0.6, 1.6)          # the short way round leads past the front
            if rng.random() < 0.5: a, b = -a, -b
            dx, dy = rng.uniform(-0.004, 0.004), rng.uniform(-0.05, 0.05)
            for old in (False, True):
                o, q, t, low, why = e.run(*shelf(d, half), (dx, dy, a), b, 40.0, old)
                out[old].append(o.mode.value if o.mode.value in ("arrived", "failed") else "hangs")
        print(f"front {2 * half:.1f} m wide at {d:.2f} m: new", {k: out[False].count(k) for k in sorted(set(out[False]))}, " old", {k: out[True].count(k) for k in sorted(set(out[True]))}, f"({time.time() - t0:.0f} s)", flush=True)
        if time.time() - t0 > 270: sys.exit()
