import sys, numpy as np
from realtime import _core
from realtime.config import g1
from realtime.benchmarks.lio_bag import apply_overrides
d = np.load(sys.argv[1]); d = {k: d[k] for k in d.files}
cfg = g1.core_config().lio; apply_overrides(cfg, sys.argv[2:]); lio = _core.Lio(cfg); k = 0
# mapping with the true poses is not possible from here, so use the well constrained corridor with features
for i in range(len(d["t0"])):
    j = np.searchsorted(d["imu"][:, 0], d["t1"][i] + 0.006); lio.add_imu_batch(d["imu"][k:j]); k = j
    a, b = d["off"][i], d["off"][i + 1]; lio.process(d["t0"][i], d["t1"][i], d["xyz"][a:b], d["rel"][a:b])
P = lio.map_planes(); print("planes", len(P))
n, c, lv, sd = P[:, 3:6], P[:, 7], P[:, 8], P[:, 9:12]
for name, m in (("floor/ceiling", np.abs(n[:, 2]) > .9), ("side walls", np.abs(n[:, 1]) > .9)):
    for l in range(3):
        for lo, hi in ((6, 20), (20, 100), (100, 1e9)):
            q = m & (lv == l) & (c >= lo) & (c < hi)
            if q.sum() < 30: continue
            z = n[q, 0] / sd[q, 0]
            print(f"{name:14s} level {l} count {lo:>3.0f}+ n={q.sum():5d}  true rms nx {np.sqrt((n[q,0]**2).mean()):.4f} median|nx| {np.median(abs(n[q,0])):.4f} predicted {np.sqrt((sd[q,0]**2).mean()):.4f}  z rms {np.sqrt((z**2).mean()):.2f}  >3: {100*(abs(z)>3).mean():.1f}% >4: {100*(abs(z)>4).mean():.2f}% >6: {100*(abs(z)>6).mean():.2f}%")
