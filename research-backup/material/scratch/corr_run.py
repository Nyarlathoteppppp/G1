import sys, json, numpy as np
from realtime import _core
from realtime.config import g1
from realtime.benchmarks.lio_bag import apply_overrides
d = np.load(sys.argv[1]); d = {k: d[k] for k in d.files}; over = sys.argv[2:]
cfg = g1.core_config().lio; apply_overrides(cfg, over); lio = _core.Lio(cfg); lio.add_imu_batch(d["imu"][:1]); k = 1
E, G, loc, sig, ms, rt, ig, ps = [], [], [], [], [], [], [], []
for i in range(len(d["t0"])):
    j = np.searchsorted(d["imu"][:, 0], d["t1"][i] + 0.006); lio.add_imu_batch(d["imu"][k:j]); k = j
    a, b = d["off"][i], d["off"][i + 1]; r = lio.process(d["t0"][i], d["t1"][i], d["xyz"][a:b], d["rel"][a:b])
    if r.just_levelled: E.clear(), G.clear(), loc.clear(), sig.clear()
    if r.ok: E.append(np.asarray(r.T_world_imu)), G.append(d["gt"][i]), loc.append(max(r.localizability)), sig.append(np.sqrt(np.linalg.eigvalsh(np.asarray(lio.covariance)[3:6, 3:6])[-1])), ms.append(r.ms_total), rt.append(r.information_ratio), ig.append(r.ignored_directions), ps.append(r.position_sigma)
E, G = np.array(E), np.array(G); A = G[0] @ np.linalg.inv(E[0]); e = np.einsum("ij,njk->nik", A, E)[:, :3, 3] - G[:, :3, 3]
print(json.dumps(dict(data=sys.argv[1].split("/")[-1], over=over, travelled=round(float(np.ptp(G[:, 0, 3])), 1), end_err=np.round(e[-1], 3).tolist(), max_x=round(float(abs(e[:, 0]).max()), 3), max_yz=round(float(abs(e[:, 1:]).max()), 3),
      sigma_end=round(float(sig[-1]), 3), loc_p50=round(float(np.median(loc)), 4), loc_max=round(float(max(loc)), 4), ms_p50=round(float(np.median(ms)), 2), ratio_p5_p50_p95=np.round(np.percentile(rt, [5, 50, 95]), 1).tolist(), ignored=round(float(np.mean(ig)), 2), sigma2=round(float(ps[-1]), 2))))
