"""duo.py [-v] [filter]: A stands since the beginning. B passes him, meets him, or leaves him. Is A still in the map?"""
import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review3/tracker/p")
from probe import *

def hull_open(f, i, reach=0.10):
    """share of the side of person i that faces the robot and is neither within `reach` of an obstacle cell nor inside of (or within `reach` of) a counted track"""
    p, eye = f["people"][i], f["eye"][:2]; a0 = np.arctan2(*(eye - p)[::-1]); a = a0 + np.linspace(-1.2, 1.2, 13); h = p + 0.22 * np.column_stack([np.cos(a), np.sin(a)])
    q = centres(mask(f["m"])); q = q[np.linalg.norm(q - p, axis=1) < 0.6]; ok = np.zeros(len(h), bool)
    if len(q): ok |= np.linalg.norm(h[:, None] - q[None], axis=2).min(1) < reach
    for k in f["m"].tracks:
        if counted(k): ok |= np.linalg.norm(h - (k.position + k.velocity * (f["t"] - k.t)), axis=1) < k.radius + reach
    return float(1 - ok.mean())

def table():
    S = {}
    for gap in (0.05, 0.15, 0.30):
        d = 0.44 + gap
        for v in (0.5, 1.0):
            S[f"B passes in front, gap {gap} v {v}"] = (Path((0, 2.0, 0.0)), line((2.0 - d, 2.2), (2.0 - d, -2.2), v, 2.5))
            S[f"B passes behind, gap {gap} v {v}"] = (Path((0, 2.0, 0.0)), line((2.0 + d, 2.2), (2.0 + d, -2.2), v, 2.5))
            S[f"B passes beside, away, gap {gap} v {v}"] = (Path((0, 2.0, 0.0)), line((0.6, d), (4.2, d), v, 2.5))
            S[f"B passes beside, coming, gap {gap} v {v}"] = (Path((0, 2.0, 0.0)), line((4.2, d), (0.6, d), v, 2.5))
            S[f"both stood together, B leaves sideways, gap {gap} v {v}"] = (Path((0, 2.0, 0.0)), line((2.0, d), (2.0, 3.0), v, 2.5))
            S[f"both stood together, B leaves past the robot, gap {gap} v {v}"] = (Path((0, 2.0, 0.0)), line((2.0, d), (0.2, 1.5), v, 2.5))
            S[f"B comes out from behind A, gap {gap} v {v}"] = (Path((0, 2.0, 0.0)), line((2.0 + d, 0.0), (2.0 + d, -2.4), v, 2.5))
            S[f"B comes to A and turns back, gap {gap} v {v}"] = (Path((0, 2.0, 0.0)), Path((0, 2.0, 2.4), (2.5, 2.0, 2.4), (2.5 + (2.4 - d) / v, 2.0, d), (3.0 + (2.4 - d) / v, 2.0, d), (3.0 + 2 * (2.4 - d) / v, 2.0, 2.4)))
    return S
if __name__ == "__main__":
    a = [x for x in sys.argv[1:] if not x.startswith("-")]; only = a[0] if a else ""; seeds = int(a[1]) if len(a) > 1 else 1; legs = "-legs" in sys.argv; tot = []
    for name, (A, B) in table().items():
        if only not in name: continue
        worst = []
        for seed in range(seeds):
            A.legs = B.legs = legs; run = longest = 0; op = []; T = float(B.k[-1, 0]) + 1.0; before = []
            for f in simulate(hall(), [A, B], T, seed=seed):
                if f["t"] < 1.6: continue
                n = int((f["who"] == 0).sum()); d, c = cover(f, 0); o = hull_open(f, 0)
                if f["t"] < 2.4: before.append(c)
                gone = n >= 30 and o > 0.5; run = run + 1 if gone else 0; longest = max(longest, run); op.append(o if n >= 30 else 0)
                if "-v" in sys.argv: print(f"   {f['t']:.1f} B {np.round(f['people'][1], 2)} returns A {n} B {(f['who'] == 1).sum()} | A open {o:.2f} cells {c} track {d:.2f} |", [(k.id, k.hits, k.walks if HAS_WALKS else '', np.round(k.position, 2).tolist(), np.round(k.velocity, 2).tolist(), round(k.radius, 2)) for k in f["m"].tracks])
            worst.append((longest, max(op)))
        w = max(worst); tot.append(w[0])
        if w[0] > 0: print(f"{name:66s} A mostly uncovered for {[x[0] for x in worst]} scans, worst open share {w[1]:.2f}", flush=True)
    print(f"{len(tot)} cases, A mostly uncovered in {sum(x > 0 for x in tot)}, for more than one scan in {sum(x > 1 for x in tot)}, longest {max(tot) * 0.1:.1f} s")
