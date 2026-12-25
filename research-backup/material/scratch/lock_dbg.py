import sys, numpy as np; sys.path.insert(0, '/home/user/G1')
from realtime import _core
from realtime.config import g1
from realtime.benchmarks.lio_bag import apply_overrides
d = np.load(sys.argv[1]); d = {k: d[k] for k in d.files}; off = np.r_[0, np.cumsum(d['n'])]
lio = _core.Lio(apply_overrides(g1.core_config().lio, sys.argv[2:])); k = 0; A = None; last = None; np.set_printoptions(precision=3, suppress=True, linewidth=180); shown = 0
for i in range(len(d['t0'])):
    j = np.searchsorted(d['imu'][:, 0], d['t1'][i] + 0.006); lio.add_imu_batch(d['imu'][k:j]); k = j
    r = lio.process(d['t0'][i], d['t1'][i], d['xyz'][off[i]:off[i+1]], d['rel'][off[i]:off[i+1]]); E = np.asarray(r.T_world_imu); G = d['truth'][i]
    if r.just_levelled: A = G @ np.linalg.inv(E)
    if A is None: continue
    ex = ((A @ E)[:3, 3] - G[:3, 3])[0]
    if last is not None and (r.ignored_directions == 0 or abs(ex - last) > 0.4) and shown < 12:
        shown += 1; s = lio.last_significant(); s[:, 0] -= E[0, 3]; o = np.argsort(-s[:, 8]); print(f"scan {i} ex {last:+.3f} -> {ex:+.3f} sigma {r.position_sigma:.3f} ratio {r.information_ratio:.2f} weak {r.weak_directions} ign {r.ignored_directions} kept {r.kept_information:.2f} rows {len(s)} iter {r.iterations} matched {r.matched}/{r.points_match}"); print(s[o[:5]])
    last = ex
print('end error', round(ex, 3), 'sigma', round(r.position_sigma, 3))
