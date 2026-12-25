import sys, numpy as np
from realtime import _core
from realtime.config import g1
d = np.load(sys.argv[1]); d = {k: d[k] for k in d.files}
lio = _core.Lio(g1.core_config().lio); k = 0; shown = 0
np.set_printoptions(precision=3, suppress=True, linewidth=160)
for i in range(len(d["t0"])):
    j = np.searchsorted(d["imu"][:, 0], d["t1"][i] + 0.006); lio.add_imu_batch(d["imu"][k:j]); k = j
    a, b = d["off"][i], d["off"][i + 1]; r = lio.process(d["t0"][i], d["t1"][i], d["xyz"][a:b], d["rel"][a:b])
    if r.weak_directions and r.kept_information > 0.8:
        s = lio.last_significant(); T = np.asarray(r.T_world_imu); s[:, 0] -= T[0, 3]; o = np.argsort(-s[:, 8])
        print(f"scan {i} kept {r.kept_information:.2f} rows {len(s)} m {r.matched}"); print(s[o[:6]]); shown += 1
        if shown > 6: break
