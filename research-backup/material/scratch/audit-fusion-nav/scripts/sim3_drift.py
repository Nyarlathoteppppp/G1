"""Residual of ONE Sim(3) on a visually drifting clip. Synthetic geometry; solver is the repository's own."""
import sys
sys.path.insert(0, "/home/user/G1/fusion")
import numpy as np
from alignment.align import solve, robust, errors

def simulate(L, eps, kappa_deg, shape="line", ds=0.1, side=2.5, seed=0, walk=0.0):
    """Return true landmark XYZ and drifting visual landmark XYZ. eps: relative scale per metre. kappa: yaw deg per metre."""
    rng = np.random.default_rng(seed)
    n = int(round(L / ds)) + 1
    s = np.arange(n) * ds
    head = {"line": np.zeros(n), "arc": s / max(L, 1e-9) * np.pi / 2}[shape]
    step = ds * np.c_[np.cos(head), np.sin(head)]
    p = np.r_[[[0, 0]], np.cumsum(step[:-1], 0)]
    lsc = eps * (s - L / 2)
    yaw = np.deg2rad(kappa_deg) * (s - L / 2)
    if walk:
        lsc = lsc + np.cumsum(rng.normal(0, walk * np.sqrt(ds), n))
    sc = np.exp(lsc)
    vh = head + yaw
    vstep = (ds * sc)[:, None] * np.c_[np.cos(vh), np.sin(vh)]
    vp = np.r_[[[0, 0]], np.cumsum(vstep[:-1], 0)]
    # two static landmarks per pose, left and right, at two heights
    off = np.stack([np.c_[np.full(n, 1.5), np.full(n, side), np.full(n, .8)], np.c_[np.full(n, 1.5), np.full(n, -side), np.full(n, -.9)]], 1)
    def place(P, h, scale):
        c, s_ = np.cos(h), np.sin(h)
        o = off * scale[:, None, None]
        x = c[:, None] * o[..., 0] - s_[:, None] * o[..., 1] + P[:, None, 0]
        y = s_[:, None] * o[..., 0] + c[:, None] * o[..., 1] + P[:, None, 1]
        return np.stack([x, y, o[..., 2]], -1)
    return s, place(p, head, np.ones(n)), place(vp, vh, sc)

print("A1. straight path, dense correspondences, one Sim(3). Prediction: end residual = eps*L^2/12 (scale) or kappa*L^2/12 (yaw)")
print("   L[m]  eps[%/m]  kappa[deg/m]   rms[cm]  max[cm]  predicted_end[cm]")
for L in (5, 10, 20, 40):
    for eps, kap in ((0.005, 0), (0.01, 0), (0, 0.1), (0, 0.3)):
        s, Y, X = simulate(L, eps, kap)
        x, y = X.reshape(-1, 3), Y.reshape(-1, 3)
        T = solve(x, y); e = errors(T, x, y)
        k = eps if eps else np.deg2rad(kap)
        print(f"{L:7.0f} {100*eps:8.2f} {kap:11.2f} {100*np.sqrt(np.mean(e**2)):11.1f} {100*e.max():8.1f} {100*k*L*L/12:12.1f}")

print("\nA2. sparse manual landmarks: 6 fit + 3 check, 1 cm click noise, robust() with the default 0.12 m gate, 300 trials")
print("   L[m]  eps[%/m] kappa  fit_rejected  checks_pass(<=12cm)  median_dense_max[cm]  dense_max|passed[cm]")
for L in (5, 10, 15, 20, 30):
    for eps, kap in ((0.01, 0.1),):
        rej = ok = 0; m = []; mp = []
        for t in range(300):
            rng = np.random.default_rng(1000 + t)
            sg = rng.choice([-1, 1], 2)
            s, Y, X = simulate(L, sg[0] * eps, sg[1] * kap, seed=t)
            ii = rng.choice(len(s), 9, replace=False); jj = rng.integers(0, 2, 9)
            x = X[ii, jj] + rng.normal(0, .01, (9, 3)); y = Y[ii, jj] + rng.normal(0, .01, (9, 3))
            try:
                T, keep = robust(x[:6], y[:6], .12)
            except ValueError:
                rej += 1; continue
            c = errors(T, x[6:], y[6:]).max() <= .12
            d = errors(T, X.reshape(-1, 3), Y.reshape(-1, 3)).max()
            m.append(d); ok += c
            if c: mp.append(d)
        print(f"{L:7.0f} {100*eps:8.2f} {kap:6.2f} {rej/300:12.1%} {ok/300:16.1%} {100*np.median(m) if m else float('nan'):18.1f} {100*np.median(mp) if mp else float('nan'):20.1f}")

print("\nA3. same drift, piecewise Sim(3) windows on a 40 m path (dense correspondences)")
s, Y, X = simulate(40, 0.01, 0.1)
for W in (40, 20, 10, 5, 2.5):
    es = []
    for a in np.arange(0, 40, W):
        q = (s >= a) & (s < a + W)
        x, y = X[q].reshape(-1, 3), Y[q].reshape(-1, 3)
        es.append(errors(solve(x, y), x, y))
    e = np.concatenate(es)
    print(f"   window {W:5.1f} m  rms {100*np.sqrt(np.mean(e**2)):7.2f} cm  max {100*e.max():7.2f} cm")
