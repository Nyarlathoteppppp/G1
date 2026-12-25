import sys, numpy as np
from realtime import _core
from realtime.config import g1
from realtime.sensors.bag import BagReplay
from realtime.localization.leg_odometry import LegOdometry, LegConfig
name, topic, frame = sys.argv[1], sys.argv[2], sys.argv[3]; stop = float(sys.argv[4])
cfg = g1.core_config().lio; cfg.lidar_time_offset = 0.0087; lio = _core.Lio(cfg)
b = BagReplay(f"/home/user/data/hr2kilo/{name}.bag", topics={"/livox/imu": "imu", "/livox/lidar": "scan", topic: "joints"})
X = g1.T_IMU_LIDAR if frame == "lidar" else np.eye(4)
R_upright = np.asarray(cfg.T_body_imu)[:3, :3].T   # body -> imu
leg = LegOdometry(); pend = []; last = -1; gyro = np.zeros(3); up = np.array([0, 0, -1.]); bg = np.zeros(3); rec = []; n = 0; lv = []
for e in b.events(("imu", "scan", "joints"), 0, stop):
    if e.kind == "imu": lio.add_imu_batch(e.data[None]); last = e.data[0]; gyro = e.data[1:4]
    elif e.kind == "joints":
        n += 1
        if n % 4: continue
        r, v = e.data.position.reshape(2, 3), e.data.velocity.reshape(2, 3)
        if frame == "body": r, v = r @ R_upright.T, v @ R_upright.T
        elif frame == "lidar": r = r + X[:3, 3]
        leg.push(e.data.t, r, v, gyro - bg, up)
        q = leg.velocity()
        if q: lv.append((q[0], *q[1], q[2]))
    else: pend.append(e.data)
    while pend and last >= pend[0].t_end + 0.0087:
        s = pend.pop(0); r = lio.process(s.t0, s.t_end, s.xyz, s.rel_time)
        if r.ok: T = np.asarray(r.T_world_imu); up = T[2, :3]; bg = np.asarray(r.gyro_bias)
        st = lio.state_at(s.t_end - 0.05)
        if st and r.levelled: rec.append((s.t_end - 0.05, *(st[0][:3, :3].T @ st[1]), *st[0][:3, :3].ravel()))
rec, lv = np.array(rec), np.array(lv)
vi = np.column_stack([np.interp(rec[:, 0], lv[:, 0], lv[:, k]) for k in range(1, 5)])
m = np.linalg.norm(rec[:, 1:4], axis=1) > 0.15
e = vi[:, :3] - rec[:, 1:4]; print(name, topic, frame, "n", len(e), "moving", m.sum(), "rms", np.round(np.sqrt((e ** 2).mean(0)), 3), "moving rms", np.round(np.sqrt((e[m] ** 2).mean(0)), 3), "bias", np.round(e[m].mean(0), 3), "speed", np.round(np.linalg.norm(rec[m, 1:4], axis=1).mean(), 2))
for k in range(3): print(" axis", k, "slope leg/lio", round(float((vi[m, k] @ rec[m, 1 + k]) / (rec[m, 1 + k] @ rec[m, 1 + k])), 3), "corr", round(float(np.corrcoef(vi[m, k], rec[m, 1 + k])[0, 1]), 3))
R = rec[:, 4:].reshape(-1, 3, 3); dt = np.diff(rec[:, 0]); w1 = np.einsum("nij,nj->ni", R, vi[:, :3]); w2 = np.einsum("nij,nj->ni", R, rec[:, 1:4])
d = ((w1 - w2)[1:] * dt[:, None]).cumsum(0); print(" integrated position error end", np.round(d[-1], 2), "max", np.round(np.abs(d).max(0), 2), "path", round(float((np.linalg.norm(w2[1:], axis=1) * dt).sum()), 1), "sigma mean", round(float(vi[m, 3].mean()), 2))
