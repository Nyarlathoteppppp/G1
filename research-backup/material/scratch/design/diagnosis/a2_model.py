"""Does the response model reproduce the recorded motion of the simulated robot, given the commands it received?"""
import numpy as np
from common import *
from body import simulate
err = {h: [] for h in (0.5, 1.0, 1.5, 2.0)}
for seed, (tc, who) in RUNS.items():
    d = load(seed); C = d["calls"]; t = np.array([c["t"] for c in C]); q = np.array([c["true"] for c in C]); s = np.array([c["sent"] for c in C])
    for n in range(4, len(C) - 22):
        if t[n] < 6.2 or t[n] + 2.0 > tc: continue
        tt = t[n] + 0.02 * np.arange(100)
        cm = np.stack([np.interp(tt, t, s[:, k]) for k in range(3)], 1)[None]
        # mean velocity over one step cycle before, body frame
        m = 4; dp = (q[n, :2] - q[n - m, :2]) / (t[n] - t[n - m]); a = q[n, 2]
        # better: model velocity from running the model from 2 s earlier
        i = max(0, n - 20); T = t[i] + 0.02 * np.arange(int(round((t[n] - t[i]) / 0.02)))
        if len(T):
            c0 = np.stack([np.interp(T, t, s[:, k]) for k in range(3)], 1)[None]
            _, V = simulate(q[i], np.zeros(3), s[i], c0, delay=0.0, slew=False)
            v0 = V[0, -1]
        else: v0 = np.zeros(3)
        Q, _ = simulate(q[n], v0, s[n], cm, delay=0.0, slew=False)
        for h in err:
            k = int(h / 0.02) - 1; p = np.array([np.interp(t[n] + h, t, q[:, j]) for j in range(2)])
            e = Q[0, k, :2] - p; yaw = np.interp(t[n] + h, t, np.unwrap(q[:, 2])) - q[n, 2]
            err[h].append([*e, np.linalg.norm(e), Q[0, k, 2] - q[n, 2] - yaw])
for h, e in err.items():
    e = np.array(e); print(f"after {h:.1f} s: mean err x {e[:,0].mean():.3f} y {e[:,1].mean():.3f}; |err| p50 {np.percentile(e[:,2],50):.3f} p90 {np.percentile(e[:,2],90):.3f} max {e[:,2].max():.3f}; yaw err p90 {np.percentile(np.abs(e[:,3]),90):.3f}  n={len(e)}")
