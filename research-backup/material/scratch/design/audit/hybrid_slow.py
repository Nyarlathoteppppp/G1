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
        self.w = SCENES[scene](); self.scene, self.ids = self.w.scene()
        self.hist, self.lidar = PoseHistory(dt=0.02), Mid360(np.random.default_rng([seed, noise, 5]))
        self.cfg = core_config(); self.local = _core.LocalMap(self.cfg.local_map); self.first = True
        self.T_imu_body = inv(T_BODY_IMU); self.boxes = boxes(); self.keep = keep; self.last = None
        self.origin = np.asarray(self.cfg.lio.T_imu_lidar)[:3, 3]
    def imu(self, q):
        c, s = np.cos(q[2]), np.sin(q[2])
        T = np.eye(4); T[:2, :2] = [[c, -s], [s, c]]; T[:3, 3] = [q[0], q[1], STANDING_PELVIS_HEIGHT]
        return T @ T_BODY_IMU
    def pose(self, t, q):
        T = self.imu(q); self.hist.add(t, T[:3, :3], T[:3, 3])
    def __call__(self, t, body, people, hall, eyes, still):
        for i, w in zip(self.ids, people): self.scene.move(i, np.array([*w.position(), w.height / 2], np.float32))
        s = self.lidar.scan(self.scene, self.hist, t)
        X = np.asarray(self.cfg.lio.T_imu_lidar)
        p = s.xyz @ X[:3, :3].T + X[:3, 3]                                                      # in the IMU frame at the time of the shot
        rng_ = np.linalg.norm(s.xyz, axis=1); keep = rng_ > self.cfg.lio.min_range
        for b in self.boxes:
            lo, hi = b; keep &= ~((p >= lo) & (p <= hi)).all(1)
        p, rel = p[keep], s.rel_time[keep]
        R, o = self.hist.at(s.t0 + rel.astype(float)); W = (np.einsum("nij,nj->ni", R, p) + o).astype(np.float32)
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
