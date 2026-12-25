"""Planar body as in the bench, but the map and the tracks come from the real LocalMap, fed by the simulated MID-360 (scene.cast, no MuJoCo) with true poses."""
import sys
from types import SimpleNamespace
import numpy as np
sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/design/audit")
from realtime import _core
from realtime.config import g1
from realtime.config.g1 import T_BODY_IMU, STANDING_PELVIS_HEIGHT, core_config
from realtime.geometry import inv, make, transform
from realtime.runtime.messages import LocalView
from realtime.simulation.sensors import Mid360, PoseHistory
from realtime.simulation.world import SCENES

def boxes():
    out, T = [], inv(T_BODY_IMU)
    for lo, hi in [([-0.24, -0.26, -1.40], [0.20, 0.26, 0.10]), ([-0.34, 0.10, -0.80], [0.42, 0.44, 0.00]), ([-0.34, -0.44, -0.80], [0.42, -0.10, 0.00])]:   # config/g1.py self_filter
        c = np.array([[x, y, z + g1.T_BODY_LIDAR[2, 3]] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])
        p = c @ T[:3, :3].T + T[:3, 3]; out.append((p.min(0), p.max(0)))
    return out

class Real:
    """hook of bench2.run: called at every scan, needs the poses in between, which `pose` collects."""
    def __init__(self, seed, noise, scene="crossing", keep=False):
        self.way = []; X = np.asarray(core_config().lio.T_imu_lidar); self.A = T_BODY_IMU[:3, :3] @ X[:3, :3]; self.a = T_BODY_IMU[:3, :3] @ X[:3, 3] + T_BODY_IMU[:3, 3] + [0, 0, STANDING_PELVIS_HEIGHT]; self.w = SCENES[scene](); self.scene, self.ids = self.w.scene()
        self.hist, self.lidar = PoseHistory(dt=0.02), Mid360(np.random.default_rng([seed, noise, 5]))
        self.cfg = core_config(); self.local = _core.LocalMap(self.cfg.local_map); self.first = True
        self.T_imu_body = inv(T_BODY_IMU); self.boxes = boxes(); self.keep = keep; self.last = None
        self.origin = np.asarray(self.cfg.lio.T_imu_lidar)[:3, 3]
    def imu(self, q):
        c, s = np.cos(q[2]), np.sin(q[2])
        T = np.eye(4); T[:2, :2] = [[c, -s], [s, c]]; T[:3, 3] = [q[0], q[1], STANDING_PELVIS_HEIGHT]
        return T @ T_BODY_IMU
    def pose(self, t, q):
        self.way.append((t, *q))
        if len(self.way) > 12: del self.way[0]
    def __call__(self, t, body, people, hall, eyes, still):
        for i, w in zip(self.ids, people): self.scene.move(i, np.array([*w.position(), w.height / 2], np.float32))
        # the same as Mid360.scan and the undistortion with the true poses, for a body that moves in the plane
        M, n = self.lidar, self.lidar.points; rel = (np.arange(n) + .5) * M.period / n; w = np.array(self.way); at = [np.interp(t - M.period + rel, w[:, 0], w[:, k]) for k in (1, 2, 3)]
        cs, sn = np.cos(at[2]), np.sin(at[2]); d = M.directions(t - M.period + rel)
        turn = lambda v: np.column_stack([cs * v[:, 0] - sn * v[:, 1], sn * v[:, 0] + cs * v[:, 1], v[:, 2]])
        noisy = d + M.rng.normal(0, M.angle_sigma, d.shape); noisy /= np.sqrt((noisy ** 2).sum(1))[:, None]; shift = np.column_stack([at[0], at[1], np.zeros(n)])
        o = turn(np.broadcast_to(self.a, (n, 3))) + shift
        r, _, _ = self.scene.cast(o.astype(np.float32), turn(noisy @ self.A.T).astype(np.float32), M.max_range)
        r = r + M.rng.normal(0, M.range_sigma, n); keep = np.isfinite(r) & (r > max(0.1, self.cfg.lio.min_range)) & (M.rng.random(n) > M.dropout)
        b = np.where(keep, r, 0)[:, None] * (d @ self.A.T) + self.a                                   # in the body frame at the time of the shot, z above the ground
        z = b[:, 2] - STANDING_PELVIS_HEIGHT - g1.T_BODY_LIDAR[2, 3]
        for lo, hi in (((-0.24, -0.26, -1.40), (0.20, 0.26, 0.10)), ((-0.34, 0.10, -0.80), (0.42, 0.44, 0.00)), ((-0.34, -0.44, -0.80), (0.42, -0.10, 0.00))):
            keep &= ~((b[:, 0] >= lo[0]) & (b[:, 0] <= hi[0]) & (b[:, 1] >= lo[1]) & (b[:, 1] <= hi[1]) & (z >= lo[2]) & (z <= hi[2]))
        W = (turn(b) + shift)[keep].astype(np.float32)
        T = self.imu(body.q); foot = np.array([body.q[0], body.q[1], 0.0])
        if self.first: self.local.assume_free(foot[0], foot[1], 1.0, foot[2]); self.first = False
        self.local.update(t, W, T[:3, 3] + T[:3, :3] @ self.origin, foot)
        self.points = W
        v = LocalView.of(t, self.local)                                                        # its tracks are references into the live map: copy them
        tr = [SimpleNamespace(position=np.array(k.position), velocity=np.array(k.velocity), covariance=np.array(k.covariance), t=float(k.t), hits=int(k.hits), radius=float(k.radius)) for k in v.tracks]
        self.last = LocalView(v.t, v.state, v.ground, v.esdf, v.grid_origin, v.config, tr, v.blind)
        return self.last

class Live:
    """What GlobalPlanner asks of a global map: the hall, with the obstacles of the live local map stamped on it."""
    def __init__(self, hall): self.h, self.cell = hall, hall.cell
    def make_patch(self, i, local, T, compress=False): return local
    def snapshot(self, live, T, keep):
        h = self.h
        if live is None: return h.state, h.esdf, h.origin
        s = h.state.copy(); j, i = np.nonzero(live.state >= 2)
        x = np.asarray(live.grid_origin)[0] + (i + .5) * h.cell; y = np.asarray(live.grid_origin)[1] + (j + .5) * h.cell
        a, b = np.floor((x - h.origin[0]) / h.cell).astype(int), np.floor((y - h.origin[1]) / h.cell).astype(int)
        m = (a >= 0) & (b >= 0) & (a < s.shape[1]) & (b < s.shape[0]); s[b[m], a[m]] = 2
        e = np.maximum(0, (_core.distance_transform((s >= 2).astype(np.uint8)) - 0.5) * h.cell).astype(np.float32)
        return s, e, h.origin
