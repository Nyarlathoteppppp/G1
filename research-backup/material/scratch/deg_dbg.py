import sys, numpy as np; sys.path.insert(0, '/home/user/G1')
from realtime import _core
from realtime.config import g1
from realtime.geometry import inv
from realtime.benchmarks.degeneracy import blank_corridor
from realtime.benchmarks.lio_bag import apply_overrides
from realtime.simulation.synthetic import walk
seed = int(sys.argv[1]); run = walk(blank_corridor(), 48.0, seed=seed)
np.savez('/tmp/claude-0/s/952302915169/scratchpad/corr/walk%d.npz' % seed, imu=run.imu, vel=run.velocity, truth=np.array(run.truth), n=np.array([len(s.xyz) for s in run.scans]), xyz=np.concatenate([s.xyz for s in run.scans]), rel=np.concatenate([s.rel_time for s in run.scans]), t0=[s.t0 for s in run.scans], t1=[s.t_end for s in run.scans])
lio = _core.Lio(apply_overrides(g1.core_config().lio, sys.argv[2:])); k = 0; A = None; np.set_printoptions(precision=4, suppress=True, linewidth=200)
for i, (scan, G) in enumerate(zip(run.scans, run.truth)):
    j = np.searchsorted(run.imu[:, 0], scan.t_end + 0.006); lio.add_imu_batch(run.imu[k:j]); k = j
    r = lio.process(scan.t0, scan.t_end, scan.xyz, scan.rel_time); E = np.asarray(r.T_world_imu)
    if r.just_levelled: A = G @ inv(E); print('levelled at', i, 'gravity', np.round(r.gravity, 4), 'ba', np.round(r.accel_bias, 4))
    if A is None or i % 30: continue
    e = (A @ E)[:3, 3] - G[:3, 3]; P = np.asarray(lio.covariance); sum_ = np.asarray(r.gravity) + E[:3, :3] @ -np.asarray(r.accel_bias)
    q = min(len(run.velocity) - 1, np.searchsorted(run.velocity[:, 0], scan.t_end)); vt = G[:3, :3] @ run.velocity[q, 1:]
    print(f"{i:4d} t={scan.t_end:5.1f} ex={e[0]:+8.3f} ey={e[1]:+.4f} vx err={r.velocity[0]-vt[0]:+.4f} sv={np.sqrt(P[6,6]):.4f} sp={r.position_sigma:.3f} ign={r.ignored_directions} g+ba x={sum_[0]:+.4f} sg={np.sqrt(P[15,15]):.4f} sba={np.sqrt(P[12,12]):.4f} g={np.round(r.gravity[:2],4)} ba={np.round(r.accel_bias,4)}")
