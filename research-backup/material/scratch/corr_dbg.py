import sys, numpy as np
from realtime import _core
from realtime.config import g1
from realtime.benchmarks.lio_bag import apply_overrides
d = np.load(sys.argv[1]); d = {k: d[k] for k in d.files}
cfg = g1.core_config().lio; apply_overrides(cfg, sys.argv[2:]); lio = _core.Lio(cfg); k = 0; A = None
for i in range(len(d["t0"])):
    j = np.searchsorted(d["imu"][:, 0], d["t1"][i] + 0.006); lio.add_imu_batch(d["imu"][k:j]); k = j
    a, b = d["off"][i], d["off"][i + 1]; r = lio.process(d["t0"][i], d["t1"][i], d["xyz"][a:b], d["rel"][a:b]); E = np.asarray(r.T_world_imu); G = d["gt"][i]
    if r.just_levelled: A = G @ np.linalg.inv(E); print("levelled", i, "g", np.round(r.gravity, 3), "ba", np.round(r.accel_bias, 3))
    if A is None: continue
    e = (A @ E)[:3, 3] - G[:3, 3]; v = (d["gt"][i][:3, 3] - d["gt"][i - 1][:3, 3]) / 0.1
    if i % 25 == 0 or (r.ignored_directions == 0 and i < 260): print(f"{i:4d} t={d['t1'][i]:5.1f} ex={e[0]:+7.3f} vx={r.velocity[0]:+.3f} (true {v[0]:+.3f}) sig={r.position_sigma:.3f} ratio={r.information_ratio:6.2f} weak={r.weak_directions} ign={r.ignored_directions} kept={r.kept_information:6.2f} m={r.matched} loc={max(r.localizability):.3f} ba={np.round(r.accel_bias, 3)} g={np.round(r.gravity[:2], 3)}")
