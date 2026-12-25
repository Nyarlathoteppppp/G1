"""Terms of the score: what was chosen, and what the candidate would have cost that really avoids the person best (true future, fitted response).
a4_terms.py SEED FROM TO"""
import sys
import numpy as np
from common import *
from body import simulate
from a3_avoidable import walkers_at, model_velocity, gaps, DT, N

def terms(T, c):
    v0 = c["velocity"]
    vx, vy, wz = T[:, 0], T[:, 1], T[:, 2]
    return np.column_stack([T[:, 4], 0.5 * T[:, 5], 0.8 * T[:, 6], 1.2 * T[:, 10], 8 * T[:, 9], 1.5 * T[:, 7],
                            0.15 * (np.abs(vx - v0[0]) + 0.6 * np.abs(wz - v0[2])), 1.2 * np.abs(vy), np.where(vx < 0, 0.3 - vx, 0)])
NAMES = "goal head clear dyn 8risk miss smooth lateral back".split()

if __name__ == "__main__":
    seed, lo, hi = int(sys.argv[1]), float(sys.argv[2]), float(sys.argv[3]); tc, who = RUNS[seed]; d = load(seed); C = d["calls"]
    step = int(sys.argv[4]) if len(sys.argv) > 4 else 1
    print(" " * 44 + "true gap | score = " + " ".join(f"{n:>7s}" for n in NAMES))
    for n, c in list(enumerate(C))[::step]:
        if not lo <= c["t"] <= hi or c["table"] is None: continue
        T = c["table"]; W = walkers_at(c["t"] + DT * (np.arange(N) + 1)); v0 = model_velocity(C, n)
        cmd = np.repeat(T[:, None, :3].astype(float), N, 1); Q, _ = simulate(c["true"], v0, c["sent"], cmd); g = gaps(Q[:, ::2], W[::2], (0, 2))
        E = terms(T, c); i = int(np.argmin(T[:, 3])); j = int(np.argmax(g)); st = np.flatnonzero((np.abs(T[:, :3]) < 1e-6).all(1))
        w = c["walkers"][who]; u = w[1] / max(1e-9, np.linalg.norm(w[1])); rel = c["true"][:2] - w[0]
        m = min(c["moving"], key=lambda m: np.linalg.norm(m[0] - w[0]), default=None)
        print(f"{c['t']:.2f} lead {rel @ u:5.2f} off {rel @ np.array([-u[1], u[0]]):5.2f} yaw {c['true'][2]:5.2f} v {v0[0]:5.2f} {v0[1]:5.2f} track v {np.linalg.norm(m[1]) if m else -1:.2f} r {m[2] if m else 0:.2f} sv {m[3] if m else 0:.2f}; {len(T)} candidates, {int((g > 0.1).sum())} pass with >0.1 m, {int((g > 0).sum())} without contact")
        for tag, k in (("chosen", i), ("really best", j)) + ((("stand", int(st[0])),) if len(st) else ()):
            print(f"     {tag:12s} ({T[k,0]:5.2f} {T[k,1]:5.2f} {T[k,2]:5.2f})      {g[k]:6.2f}   | {T[k,3]:5.2f} = " + " ".join(f"{e:7.2f}" for e in E[k]) + f"   check {E[k].sum() - T[k,3]:5.2f} rank {int((T[:, 3] < T[k, 3]).sum())}")
