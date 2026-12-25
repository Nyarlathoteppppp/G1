"""Synthetic featureless corridor: does the filter slide along the axis, and does it know?"""
import sys, json, numpy as np
from realtime import _core
from realtime.config import g1
from realtime.simulation.world import World
from realtime.simulation.sensors import Mid360, ImuModel, PoseHistory
from realtime.benchmarks.lio_bag import apply_overrides
from scipy.spatial.transform import Rotation as Rot

def main():
    seed = int(sys.argv[1]); feat = sys.argv[2] == "features"; over = sys.argv[3:]
    rng = np.random.default_rng(seed)
    L = 60.0
    w = World(); w.floor(-15, -1.2, L + 15, 1.2)
    w.wall(-15, -1.26, L + 15, -1.26, h=2.7); w.wall(-15, 1.26, L + 15, 1.26, h=2.7)
    w.box(-15, -1.3, 2.7, L + 15, 1.3, 2.8)
    if feat:
        for x in np.arange(3, L + 10, 6.0): w.box(x, 1.0, 0, x + 0.4, 1.2, 1.2)
    # a room at the start so that the map begins well constrained
    w.wall(-15, -1.26, -15, 1.26, h=2.7)
    scene, _ = w.scene()
    cfg = g1.core_config().lio
    apply_overrides(cfg, over)
    lio = _core.Lio(cfg); lidar = Mid360(rng); imu = ImuModel(rng); hist = PoseHistory(seconds=0.6)
    dt = 1 / 1000.0; Tbi = np.linalg.inv(cfg.T_body_imu) if False else np.asarray(cfg.T_body_imu)
    def pose(t):
        # stand 3 s, accelerate, walk 0.6 m/s with gait bob and yaw sway
        u = max(0.0, t - 3.0); s = 0.6 * (u - 1 + np.exp(-u)) if u > 0 else 0.0
        a = min(1.0, u)
        f = 1.8
        x = -10.0 + s; y = 0.02 * a * np.sin(2 * np.pi * f / 2 * t); z = 0.75 + 0.015 * a * np.sin(2 * np.pi * f * t)
        r = Rot.from_euler("zyx", [0.05 * a * np.sin(2 * np.pi * f / 2 * t), 0.02 * a * np.sin(2 * np.pi * f * t + 1), 0.02 * a * np.sin(2 * np.pi * f / 2 * t + .5)])
        T = np.eye(4); T[:3, :3] = r.as_matrix(); T[:3, 3] = x, y, z
        return T @ Tbi
    T0 = pose(0); n = 0; t = 0.0; steps = int(float(75) / dt)
    P = [T0[:3, 3]]; Rm = [T0[:3, :3]]
    acc = []; out = []; ts = []; est = []; loc = []
    prev = [pose(-dt), T0]
    err = []
    w_sum = np.zeros(6); cnt = 0; g = np.array([0, 0, -9.80665])
    for k in range(1, steps):
        t = k * dt; T = pose(t)
        a_w = (T[:3, 3] - 2 * prev[1][:3, 3] + prev[0][:3, 3]) / dt ** 2
        om = Rot.from_matrix(prev[1][:3, :3].T @ T[:3, :3]).as_rotvec() / dt
        f_b = prev[1][:3, :3].T @ (a_w - g)
        w_sum += np.r_[om, f_b]; cnt += 1
        prev = [prev[1], T]
        if k % 2 == 0: hist.add(t, T[:3, :3], T[:3, 3])
        if cnt == 5:
            m = imu.measure(w_sum / cnt); lio.add_imu(t - 2.5 * dt, m[:3], m[3:]); w_sum[:] = 0; cnt = 0
        if k % 100 == 0 and t > 0.8:
            s = lidar.scan(scene, hist, t)
            r = lio.process(s.t0, s.t_end - 0.0025, s.xyz, s.rel_time)
            if r.just_levelled: ref = T.copy(); refe = np.asarray(r.T_world_imu).copy()
            if r.ok and r.levelled:
                est.append(np.asarray(r.T_world_imu)); loc.append(np.max(r.localizability)); ts.append(t); out.append(T.copy())
                P6 = np.asarray(lio.covariance)
                err.append(np.sqrt(np.max(np.linalg.eigvalsh(P6[3:6, 3:6]))))
    E = np.array(est); G = np.array(out)
    A = G[0] @ np.linalg.inv(E[0]); E2 = np.einsum("ij,njk->nik", A, E)
    d = E2[:, :3, 3] - G[:, :3, 3]
    print(json.dumps(dict(seed=seed, features=feat, over=over, travelled=round(float(G[-1, 0, 3] - G[0, 0, 3]), 1), end_err=np.round(d[-1], 3).tolist(), max_x=round(float(np.abs(d[:, 0]).max()), 3),
          max_yz=round(float(np.abs(d[:, 1:]).max()), 3), sigma_end=round(float(err[-1]), 3), loc_p50=round(float(np.median(loc)), 4), loc_max=round(float(np.max(loc)), 4))))
main()
