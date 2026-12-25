"""meetup.py [-v] [name filter] [seeds]: A stands at (2.0, 0). B walks up to him and stops `gap` before him (hull to hull), both stand for 2 s, then one of them leaves."""
import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review3/tracker/p")
from probe import *
from duo import hull_open

def cases():
    out = {}; A0 = np.array([2.0, 0.0])
    for deg in (0, 45, 90, 135, 180, 225, 270, 315):
        u = np.array([np.cos(np.radians(deg)), np.sin(np.radians(deg))])
        for gap in (0.15, 0.30):
            for v in (0.7, 1.1):
                d = 0.44 + gap; far = A0 + u * min(2.6, 2.6 if deg not in (180,) else 1.55); stop = A0 + u * d
                t0 = 2.5; t1 = t0 + np.linalg.norm(far - stop) / v
                B = Path((0, *far), (t0, *far), (t1, *stop))
                out[f"from {deg:3d} deg gap {gap} v {v} then stay"] = (Path((0, *A0)), B, t1 + 2.5)
                w = A0 - u * 1.4 if deg != 0 else A0 + np.array([0.0, 1.6])
                out[f"from {deg:3d} deg gap {gap} v {v} then A leaves"] = (Path((0, *A0), (t1 + 0.3, *A0), (t1 + 0.3 + 1.5 / 0.8, *w)), B, t1 + 2.5)
    return out
if __name__ == "__main__":
    a = [x for x in sys.argv[1:] if not x.startswith("-")]; only = a[0] if a else ""; seeds = [int(x) for x in a[1:]] or [0]; legs = "-legs" in sys.argv; tot = []
    for name, (A, B, T) in cases().items():
        if only not in name: continue
        for seed in seeds:
            A.legs = B.legs = legs; run = [0, 0]; longest = [0, 0]; worst = [0, 0]; when = [0, 0]
            for f in simulate(hall(), [A, B], T, seed=seed):
                if f["t"] < 1.6: continue
                line_ = []
                for i in (0, 1):
                    n = int((f["who"] == i).sum()); d, c = cover(f, i); o = hull_open(f, i) if n >= 30 else 0.0
                    gone = n >= 30 and o > 0.5; run[i] = run[i] + 1 if gone else 0
                    if run[i] > longest[i]: longest[i], when[i] = run[i], f["t"]
                    worst[i] = max(worst[i], o); line_.append(f"{'AB'[i]} {np.round(f['people'][i], 2)} n {n} open {o:.2f} cells {c} track {d:.2f}")
                if "-v" in sys.argv: print(f"   {f['t']:.1f} " + " | ".join(line_) + " |", [(k.id, k.hits, k.walks if HAS_WALKS else '', np.round(k.position, 2).tolist(), np.round(k.velocity, 2).tolist(), round(k.radius, 2)) for k in f["m"].tracks])
            tot.append((longest, name, seed))
            if max(longest) > 1: print(f"{name:48s} seed {seed}: A mostly uncovered for {longest[0]} scans (until {when[0]:.1f}), B for {longest[1]} (until {when[1]:.1f}), worst open share {worst[0]:.2f} {worst[1]:.2f}", flush=True)
    L = np.array([t[0] for t in tot]); print(f"{len(L)} runs: somebody mostly uncovered for more than one scan in {(L.max(1) > 1).sum()}, for 0.3 s or more in {(L.max(1) >= 3).sum()}, longest {L.max() * 0.1:.1f} s")
