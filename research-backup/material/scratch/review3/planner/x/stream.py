"""Every P seconds somebody crosses the way at x = 4, all in the same direction or in turns from both sides. How long until the robot is across?"""
import sys, numpy as np
sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review3/planner/x")
import lab as L
hall = L.Hall((-6.0, -8.0, 16.0, 8.0)); args = sys.argv[2:]
def conf():
    c = L.NavigatorConfig()
    for a in args:
        k, v = a.split("="); setattr(c.local, k, float(v))
    return c
def stream(period, both, speed=1.1, n=16, lane=0.0):
    out = []
    for k in range(n):
        u = -1 if both and k % 2 else 1
        out.append(L.line((4.0 + lane * u, -7.0 * u), (0, u), speed, t0=k * period))
    return out
for period in [float(p) for p in sys.argv[1].split(",")]:
    for both in (False, True):
        for seed in (0, 1):
            n = int(60 / period) + 1
            r = L.go(hall, stream(period, both, n=n), (0.0, 0.0, 0.0), (8.0, 0.0), max_time=65.0, config=conf, seed=seed)
            x = r["q"][:, 0]; k = np.argmax(x > 4.6) if (x > 4.6).any() else -1
            print(f"every {period} s {'both sides' if both else 'one side  '} seed {seed}: {r['mode']:8s} across after {r['t'][k] - 0.6 if k > 0 else np.nan:5.1f} s, took {r['took']:5.1f} s path {r['path_m']:4.1f} m stood {r['stood']:4.1f} s gap {r['gap_m']:5.2f} contacts {len(r['contacts'])} furthest back {x.min():5.2f} aside {r['aside']:4.2f}", flush=True)
