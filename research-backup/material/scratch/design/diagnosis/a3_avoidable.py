"""Until when could the contact still be avoided, by which manoeuvre? True future of the person, fitted response model.
a3_avoidable.py SEED FROM"""
import itertools, sys
import numpy as np
from common import *
from body import simulate
from realtime.simulation.world import SCENES

DT = 0.02
def walkers_at(times):
    w = SCENES["crossing"]().walkers; out = np.empty((len(times), 3, 2)); 
    for i, tt in enumerate(times):
        for k, x in enumerate(w):
            s = max(0.0, tt - x.start) * x.speed; s = s % x._l[-1]
            out[i, k] = [np.interp(s, x._l, x._r[:, j]) for j in (0, 1)]
    return out

def model_velocity(C, n):
    t = np.array([c["t"] for c in C]); s = np.array([c["sent"] for c in C]); i = max(0, n - 20)
    T = t[i] + DT * np.arange(int(round((t[n] - t[i]) / DT)))
    if not len(T): return np.zeros(3)
    c0 = np.stack([np.interp(T, t, s[:, k]) for k in range(3)], 1)[None]
    return simulate(C[i]["true"], np.zeros(3), s[i], c0, delay=0.0, slew=False)[1][0, -1]

VX, VY, WZ = (-0.3, -0.15, 0.0, 0.25, 0.5), (-0.3, 0.0, 0.3), (-0.6, -0.3, 0.0, 0.3, 0.6)
ONE = np.array([c for c in itertools.product(VX, VY, WZ)])
N = 225
TIMES = DT * np.arange(N)
SW = (0.3, 0.6, 0.9, 1.3, 1.8, 2.4)

def gaps(Q, W, who):
    out = np.full(Q.shape[0], np.inf)
    for k in who:
        out = np.minimum(out, hull_gap(Q, W[None, :, k]).min(1))
    return out

if __name__ == "__main__":
    seed, lo = int(sys.argv[1]), float(sys.argv[2]); tc, who = RUNS[seed]; d = load(seed); C = d["calls"]
    # check of the walker model against the recording
    t, P = people(d); e = np.linalg.norm(walkers_at(t)[:, who] - P[:, who], axis=1); print("walker model error max", e.max().round(4))
    second = ONE[np.isin(ONE[:, 2], (-0.6, 0.0, 0.6))]
    print("   t    lead  off   | keep going | stand | best 1-phase: gap (cmd)               | best 2-phase: gap (cmd until s, cmd)                       | planner's choice held: gap")
    for n, c in enumerate(C):
        if not lo <= c["t"] <= tc + 0.02: continue
        if (n % 2) and c["t"] < tc - 3: continue
        W = walkers_at(c["t"] + DT * (np.arange(N) + 1)); v0 = model_velocity(C, n); q0 = c["true"]; sent = c["sent"]
        one = np.repeat(ONE[:, None], N, 1); Q, _ = simulate(q0, v0, sent, one); g1_ = gaps(Q, W, (0, 2)); i = int(np.argmax(g1_))
        st, _ = simulate(q0, v0, sent, np.zeros((1, N, 3))); gs = gaps(st, W, (0, 2))[0]
        kp, _ = simulate(q0, v0, sent, np.repeat(np.asarray(sent)[None, None], N, 1)); gk = gaps(kp, W, (0, 2))[0]
        pl, _ = simulate(q0, v0, sent, np.repeat(np.asarray(c["command"])[None, None], N, 1)); gp = gaps(pl, W, (0, 2))[0]
        best = (-9, None)
        for sw in SW:
            k = int(sw / DT); A = np.repeat(ONE, len(second), 0); B = np.tile(second, (len(ONE), 1))
            seq = np.concatenate([np.repeat(A[:, None], k, 1), np.repeat(B[:, None], N - k, 1)], 1)
            # coarse in time to be quick
            Q, _ = simulate(q0, v0, sent, seq[:, :N]); g = gaps(Q[:, ::3], W[::3], (0, 2)); j = int(np.argmax(g))
            if g[j] > best[0]: best = (g[j], (A[j], sw, B[j]))
        w = c["walkers"][who]; u = w[1] / max(1e-9, np.linalg.norm(w[1])); rel = q0[:2] - w[0]
        f = lambda x: "(" + " ".join(f"{y:5.2f}" for y in x) + ")"
        print(f"{c['t']:6.2f} {rel @ u:5.2f} {rel @ np.array([-u[1], u[0]]):5.2f} | {gk:5.2f} | {gs:5.2f} | {g1_[i]:5.2f} {f(ONE[i])} | {best[0]:5.2f} {f(best[1][0])} {best[1][1]:.1f}s {f(best[1][2])} | {gp:5.2f} {f(c['command'])}", flush=True)
