from common import *
S = [full(f) for f in sorted(glob.glob(A + "rec/*.pkl"))]; ids = {o.seed for o in S}
B = [o for o in bench(np.load(A + "bench_1000.npy", allow_pickle=True).item()) if o.seed in ids]
G = np.load(A + "full_gaps.npy", allow_pickle=True).item(); old = []
for s, d in G.items():
    o = Run(); tr = d["tr"]; o.seed = s; o.t, o.q, o.v, o.cmd, o.limit = tr[:, 0], tr[:, 1:4], tr[:, 4:7], tr[:, 7:10], tr[:, 10]; o.P, o.V, o.g, o.contacts = d["P"], d["V"], d["g"], []; old.append(o)
Ball = bench(np.load(A + "bench_1000.npy", allow_pickle=True).item())
def cut(o):
    e = o.contacts[0][0] if getattr(o, "contacts", None) and o.contacts[0][0] > 6.2 else 1e9
    d = np.linalg.norm(o.q[:, :2] - [10., 0], axis=1); a = np.nonzero(d < .31)[0]; e = min(e, o.t[a[0]] if len(a) else 1e9)
    return (o.t > 6.8) & (o.t < e)
for name, R in (("full, 16 recorded", S), ("bench, same 16", B), ("full with the defect, 40", old), ("bench, 40", Ball)):
    T = np.zeros(5); st = 0; near2 = 0; flips = 0; n = 0; start = []
    for o in R:
        m = cut(o); c = np.hypot(o.cmd[:, 0], o.cmd[:, 1]); z = m & (c < .06); d = np.stack([np.linalg.norm(o.P[:, j] - o.q[:, :2], axis=1) for j in range(3)], 1); goal = np.linalg.norm(o.q[:, :2] - [10., 0], axis=1)
        w02 = np.minimum(d[:, 0], d[:, 2]) < 2.5; w1 = d[:, 1] < 2.0; T += [(z & w02).sum() * .1, (z & ~w02 & w1).sum() * .1, (z & ~w02 & ~w1 & (goal < 1)).sum() * .1, (z & ~w02 & ~w1 & (goal >= 1)).sum() * .1, m.sum() * .1]
        near2 += (m & w02).sum() * .1; k = np.nonzero(m)[0]
        if len(k) > 1: flips += ((c[k][1:] < .06) != (c[k][:-1] < .06)).sum()
        g = np.nonzero((np.hypot(o.v[:, 0], o.v[:, 1]) > .25) & (o.t > 5.5))[0]; start.append(o.t[g[0]] if len(g) else np.nan)
    n = len(R); print(f"{name:26s} per run: time {T[4] / n:.1f} s, with walker 0/2 within 2.5 m {near2 / n:.1f} s | planned standing: near 0/2 {T[0] / n:.2f} s ({T[0] / max(near2, 1):.2f} of that time), near walker 1 {T[1] / n:.2f}, at the goal {T[2] / n:.2f}, else {T[3] / n:.2f} | go/stand changes {flips / n:.1f} | walks from t = {np.nanmedian(start):.2f}")
