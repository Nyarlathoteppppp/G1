"""gaps.py KIND SECONDS SEED..: people who start, stop, turn, creep. Scans in which somebody is neither a counted track nor an obstacle."""
import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review3/tracker/p")
from probe import *

def wander(rng, seconds, speeds, r=(1.0, 3.2), sector=None, still=(0.3, 3.0), leg=(0.3, 2.0), ramp=0.35, **kw):
    """Random phases of standing and walking, with a ramp of the speed. Stays between r[0] and r[1] metres from the robot."""
    dt = 0.02; n = int(seconds / dt) + 100; p = np.zeros((n, 2)); a = rng.uniform(-np.pi, np.pi) if sector is None else rng.uniform(*sector)
    q = rng.uniform(*r) * np.array([np.cos(a), np.sin(a)]); v = np.zeros(2); aim = np.zeros(2); left = 1.5; mode = 0
    for i in range(n):
        if left <= 0:
            mode = 1 - mode if rng.random() < 0.8 else mode
            if mode:
                for _ in range(100):
                    s = rng.choice(speeds); d = rng.uniform(0, 2 * np.pi); L = rng.uniform(*leg); u = np.array([np.cos(d), np.sin(d)]); e = q + L * u
                    way = q + np.linspace(0, 1, 9)[:, None] * L * u; R = np.linalg.norm(way, axis=1); ang = np.arctan2(e[1], e[0])
                    if R.min() > r[0] and R.max() < r[1] and (sector is None or sector[0] < ang < sector[1]): break
                else: s, L, u = 0.0, 0.2, np.zeros(2)
                aim = s * u; left = L / max(s, 0.1)
            else: aim = np.zeros(2); left = rng.uniform(*still)
        v += np.clip(aim - v, -1.2 * dt / ramp, 1.2 * dt / ramp); q = q + v * dt; p[i] = q; left -= dt
    ts = np.arange(n) * dt
    return Fn(lambda t: (np.interp(t, ts, p[:, 0]), np.interp(t, ts, p[:, 1])), **kw)

KIND = {"mixed": dict(speeds=(0.25, 0.5, 0.8, 1.2)), "slow": dict(speeds=(0.2, 0.25, 0.3, 0.35)), "shuffle": dict(speeds=(0.3, 0.5), leg=(0.05, 0.25), still=(0.2, 1.5)), "brisk": dict(speeds=(1.0, 1.4), still=(0.2, 1.2))}
if __name__ == "__main__":
    kind, seconds = sys.argv[1], float(sys.argv[2]); two = "two" in sys.argv; legs = "legs" in sys.argv; world = hall; verbose = "-v" in sys.argv
    tot = dict(n=0, gap=0, ev=0); runs = []
    for seed in [int(a) for a in sys.argv[3:] if a.isdigit()]:
        rng = np.random.default_rng(seed); ppl = [wander(rng, seconds, legs=legs, **KIND[kind]) for _ in range(2 if two else 1)]; since = [0] * len(ppl); hist = []
        for f in simulate(world(), ppl, seconds, seed=seed):
            if f["t"] < 1.6: continue
            tr = [(k.id, k.hits, HAS_WALKS and k.walks, np.round(k.position, 2).tolist(), round(float(np.linalg.norm(k.velocity)), 2), round(k.radius, 2), round(f["t"] - k.t, 1)) for k in f["m"].tracks]
            for i in range(len(ppl)):
                n = int((f["who"] == i).sum())
                if n < 15: since[i] = 0; continue                       # hidden by the other one
                d, c = cover(f, i); tot["n"] += 1
                hist.append((f["t"], i, np.round(f["people"][i], 2).tolist(), round(float(np.linalg.norm(f["vel"][i])), 2), round(d, 2), c, tr))
                if d > 0.35 and c < 3:
                    since[i] += 1; tot["gap"] += 1
                    if since[i] == 1: tot["ev"] += 1
                else:
                    if since[i] > 1:
                        runs.append((since[i], seed, i, round(f["t"], 1)))
                        if verbose:
                            for h in [h for h in hist if h[1] == i][-since[i] - 4:]: print("   ", h)
                    since[i] = 0
    print(f"{kind} {'two ' if two else ''}{'legs ' if legs else ''}: {tot['n']} person scans, {tot['gap']} with nobody there in {tot['ev']} events; longer than one scan: {sorted(runs, reverse=True)[:12]}")
