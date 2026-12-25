import numpy as np, sys
D = np.array([(0.23, 0.08, 0.165), (0.23, -0.08, 0.165), (0.02, 0.06, 0.19), (0.02, -0.06, 0.19), (-0.10, 0.0, 0.21)])
def disc_gap(q, p, r=0.22):
    c, s = np.cos(q[:, 2]), np.sin(q[:, 2]); best = np.full(len(q), np.inf)
    for x, y, rr in D:
        best = np.minimum(best, np.hypot(q[:, 0] + c * x - s * y - p[:, 0], q[:, 1] + s * x + c * y - p[:, 1]) - rr - r)
    return best
full = np.load("full_gaps.npy", allow_pickle=True).item()
bench = np.load("bench_1000.npy", allow_pickle=True).item()
for o in bench.values(): o["g"] = np.stack([disc_gap(o["tr"][:, 1:4], o["P"][:, j]) for j in range(3)], 1)
def stats(d, rel=6.2):
    keys = "T walk standcmd speedcmd v lane4 lane76 lane_any passes near<1 gap<.3 gap<.1 gap<0".split()
    R = []
    for s, o in sorted(d.items()):
        m = o["tr"][:, 0] >= rel
        tr, P, g = o["tr"][m], o["P"][m], o["g"][m]
        if not len(tr): R.append([0] * len(keys)); continue
        cmd = np.hypot(tr[:, 7], tr[:, 8]); q = tr[:, 1:3]
        l4, l76 = np.abs(q[:, 0] - 4.0) < 0.9, np.abs(q[:, 0] - 7.6) < 0.9
        n = 0; k3 = k1 = k0 = 0
        for j in range(3):
            c = np.linalg.norm(P[:, j] - q, axis=1)
            i = np.nonzero((c[1:-1] <= c[:-2]) & (c[1:-1] < c[2:]) & (c[1:-1] < 1.5))[0] + 1
            i = [a for n_, a in enumerate(i) if n_ == 0 or a - i[n_ - 1] > 10]
            n += len(i)
            for a in i:
                gm = g[max(0, a - 10):a + 11, j].min(); k3 += gm < .3; k1 += gm < .1; k0 += gm < 0
        R.append([len(tr) * .1, np.linalg.norm(np.diff(q, axis=0), axis=1).sum(), (cmd < .05).sum() * .1, cmd.mean(), np.hypot(tr[:, 4], tr[:, 5]).mean(), l4.sum() * .1, l76.sum() * .1, (l4 | l76).sum() * .1, n, (np.linalg.norm(P - q[:, None], axis=2).min(1) < 1).sum() * .1, k3, k1, k0])
    return keys, np.array(R)
if __name__ == "__main__":
    k, A = stats(full); k, B = stats(bench)
    print(f"{'':10s} full sum  bench sum ratio")
    for i, n in enumerate(k): print(f"{n:10s} {A[:, i].sum():8.1f} {B[:, i].sum():8.1f} {A[:, i].sum() / max(B[:, i].sum(), 1e-9):6.2f}   mean {A[:, i].mean():6.2f} {B[:, i].mean():6.2f}")
