"""How much of the planner's probability of contact is lost because the tracker overstates the uncertainty of the velocity?
Real error of the velocity (>= 1 s after a turn) against the sigma that the planner is given, from the recordings."""
import numpy as np
from common import RUNS, load
E, S = [], []
for seed in RUNS:
    d = load(seed)
    for c in d["calls"]:
        t = c["t"]
        for who, per, t0 in ((0, 8.4, 4.5), (2, 7.0, 11.0)):
            if t < t0 or (t - t0) % per < 1.2 or t - t0 < 2.5: continue
            p, v = np.asarray(c["walkers"][who][0])[:2], np.asarray(c["walkers"][who][1])[:2]
            if np.linalg.norm(p - c["true"][:2]) > 4.5: continue
            m = [m for m in c["moving"] if np.linalg.norm(np.asarray(m[0])[:2] - p) < 0.4]
            if m: E.append(np.asarray(m[0][1])[:2] - v); S.append(m[0][3])
E, S = np.array(E), np.array(S)
print(f"n={len(E)}: error of the velocity per axis: std x {E[:,0].std():.3f} y {E[:,1].std():.3f} m/s, mean {E.mean(0).round(3)}; sigma told to the planner: median {np.median(S):.3f}")
s = np.hypot(np.median(S), 0.15); print(f"spread used: hypot({np.median(S):.2f}, 0.15) = {s:.2f} m/s -> inner ring {1.1*s:.2f}, outer ring {2.2*s:.2f} m/s; with the real error hypot({E.std():.3f},0.15) = {np.hypot(E.std(),0.15):.2f} -> {1.1*np.hypot(E.std(),0.15):.2f}, {2.2*np.hypot(E.std(),0.15):.2f}")
# robot standing in the middle of the lane, person 2 m away, coming at 1 m/s: probability of contact by the 13 cases
def P(s, off, dist=2.0, v=1.0, half=0.22 + 0.25 + 0.10):
    w, hit = [], []
    for ring, ww in ((0, .30), (1, .0638), (2, .0529)):
        for k in range(6 if ring else 1):
            a = (k + .5 * ring) * np.pi / 3; l = 1.1 * ring * s; vx, vy = v + l * np.cos(a), l * np.sin(a)
            t = dist / vx if vx > 0 else np.inf; w.append(ww); hit.append(t < 4.2 and abs(off + vy * t) < half)
    return float(np.dot(w, hit))
for off in (0.0, 0.2, 0.4, 0.5):
    print(f"standing robot {off:.1f} m beside the line, person 2 / 3 m away: probability with the spread used {P(s, off):.2f} / {P(s, off, 3.0):.2f}; with the real one {P(np.hypot(E.std(),0.15), off):.2f} / {P(np.hypot(E.std(),0.15), off, 3.0):.2f}; with 0.08 {P(0.08, off):.2f} / {P(0.08, off, 3.0):.2f}")
