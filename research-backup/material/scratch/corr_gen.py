import sys, numpy as np
from realtime.config import g1
from realtime.simulation.world import World
from realtime.simulation.sensors import Mid360, ImuModel
from realtime.geometry import matrix_to_quat
from scipy.spatial.transform import Rotation as Rot
seed, feat, out = int(sys.argv[1]), sys.argv[2] == "features", sys.argv[3]
rng = np.random.default_rng(seed); L = 60.0
w = World(); w.floor(-15, -1.2, L + 15, 1.2)
w.wall(-15, -1.26, L + 15, -1.26, h=2.7); w.wall(-15, 1.26, L + 15, 1.26, h=2.7); w.box(-15, -1.3, 2.7, L + 15, 1.3, 2.8)
if feat:
    for x in np.arange(3, L + 10, 6.0): w.box(x, 1.0, 0, x + 0.4, 1.2, 1.2)
w.wall(-15, -1.26, -15, 1.26, h=2.7)
scene, _ = w.scene()
cfg = g1.core_config().lio; Tb = np.asarray(cfg.T_body_imu)
dt = 1e-3; T_end = 48.0; t = np.arange(-1, int(T_end / dt)) * dt
u = np.maximum(0, t - 3.0); s = 0.8 * (u - 1 + np.exp(-u)); a = np.minimum(1, u) ** 2 * (3 - 2 * np.minimum(1, u)); f = 1.8
p = np.column_stack([-10 + s, 0.02 * a * np.sin(np.pi * f * t), 0.75 + 0.015 * a * np.sin(2 * np.pi * f * t)])
R = Rot.from_euler("zyx", np.column_stack([0.05 * a * np.sin(np.pi * f * t), 0.02 * a * np.sin(2 * np.pi * f * t + 1), 0.02 * a * np.sin(np.pi * f * t + .5)]))
Ri = (R * Rot.from_matrix(Tb[:3, :3])).as_matrix(); pi = p + R.apply(Tb[:3, 3])
aw = (pi[2:] - 2 * pi[1:-1] + pi[:-2]) / dt ** 2; om = (Rot.from_matrix(Ri[:-1]).inv() * Rot.from_matrix(Ri[1:])).as_rotvec() / dt
fb = np.einsum("nji,nj->ni", Ri[1:-1], aw + [0, 0, 9.80665])
raw = np.column_stack([om[1:], fb]); n = len(raw) // 5; imu = ImuModel(rng)
rows = np.array([np.r_[t[1 + 5 * k] + 2 * dt, imu.measure(raw[5 * k:5 * k + 5].mean(0))] for k in range(n)])
class Hist:
    def at(self, q):
        i = np.clip((q - t[0]) / dt, 0, len(t) - 2); k = i.astype(int); b = (i - k)[:, None]
        return Ri[k], pi[k] * (1 - b) + pi[k + 1] * b
lidar = Mid360(rng); X, rel, off, t0s, t1s, gt = [], [], [0], [], [], []
for te in np.arange(0.9, T_end - 0.05, 0.1):
    s = lidar.scan(scene, Hist(), te); X.append(s.xyz), rel.append(s.rel_time), off.append(off[-1] + len(s.xyz)), t0s.append(s.t0), t1s.append(s.t_end)
    k = int(round((te - t[0]) / dt)); T = np.eye(4); T[:3, :3], T[:3, 3] = Ri[k], pi[k]; gt.append(T)
np.savez(out, imu=rows, xyz=np.concatenate(X), rel=np.concatenate(rel), off=off, t0=t0s, t1=t1s, gt=gt)
