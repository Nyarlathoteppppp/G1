"""Shared helpers of my experiments: simulated scans with labels, scripted people, matched runs without people."""
import copy, sys, time
import numpy as np
from realtime import _core
from realtime.config import g1
from realtime.geometry import rot
from realtime.simulation.sensors import Mid360
from realtime.simulation.synthetic import _Track
from realtime.simulation.world import World, Walker

X = np.asarray(g1.T_IMU_LIDAR)
CELL = 0.05
HAS_WALKS = hasattr(_core.LocalMapConfig(), "turning_time")


class Path:
    """Position over time by (t, x, y) way points; linear in between."""
    def __init__(self, *pts, radius=0.22, height=1.7, legs=False):
        self.k = np.array(pts, float); self.radius, self.height, self.legs = radius, height, legs
    def at(self, t):
        return np.array([np.interp(t, self.k[:, 0], self.k[:, i]) for i in (1, 2)])
    def vel(self, t):
        return (self.at(t + 1e-3) - self.at(t - 1e-3)) / 2e-3


def line(a, b, speed, start=0.0, **kw):
    a, b = np.array(a, float), np.array(b, float)
    return Path((0, *a), (start, *a), (start + np.linalg.norm(b - a) / speed, *b), **kw)


class Fn:
    """Position by a function of time."""
    def __init__(self, f, radius=0.22, height=1.7, legs=False):
        self.f, self.radius, self.height, self.legs = f, radius, height, legs
    def at(self, t): return np.asarray(self.f(t), float)
    def vel(self, t): return (self.at(t + 1e-3) - self.at(t - 1e-3)) / 2e-3


class Body:
    """Primitives of one person in the ray-cast scene."""
    def __init__(self, scene, who, no):
        self.w, self.s, self.phase, self.last = who, scene, 0.0, who.at(0.0)
        self.head = np.array([1.0, 0.0])
        c = (0.5, 0.5, 0.5)
        if not who.legs:
            self.ids = [scene.add_cylinder((*self.last, who.height / 2), who.radius, who.height, c, c, 0.4, 0.0, 1000 + no, True)]
        else:
            self.ids = [scene.add_box((0, 0, 0), (0.24, 0.40, 0.62), np.eye(3, dtype=np.float32), c, c, 0.4, 0.0, 1000 + no, True),   # trunk 0.85 .. 1.47
                        scene.add_cylinder((0, 0, 0), 0.095, 0.25, c, c, 0.4, 0.0, 1000 + no, True)]                            # head
            for _ in (0, 1):
                self.ids += [scene.add_cylinder((0, 0, 0), 0.065, 0.80, c, c, 0.4, 0.0, 1000 + no, True),                        # leg
                             scene.add_box((0, 0, 0), (0.29, 0.10, 0.09), np.eye(3, dtype=np.float32), c, c, 0.4, 0.0, 1000 + no, True),   # shoe
                             scene.add_cylinder((0, 0, 0), 0.045, 0.60, c, c, 0.4, 0.0, 1000 + no, True)]                       # arm
            self.feet = [self.last + 0.09 * np.array([0, 1.0]), self.last - 0.09 * np.array([0, 1.0])]
            self.swing = 0
    def place(self, t):
        p, v = self.w.at(t), self.w.vel(t)
        if not self.w.legs:
            self.s.move(self.ids[0], (*p, self.w.height / 2), np.eye(3, dtype=np.float32)); return
        n = np.linalg.norm(v)
        if n > 0.05: self.head = v / n
        h = self.head; side = np.array([-h[1], h[0]]); R = np.array([[h[0], -h[1], 0], [h[1], h[0], 0], [0, 0, 1]], np.float32)
        d = float(np.linalg.norm(p - self.last)); self.last = p.copy()
        step = 0.35 + 0.3 * min(n, 1.4)            # length of one step
        self.phase += d / step
        lean = []
        for i in (0, 1):
            u = (self.phase + i) % 2.0             # 0..1 stance (goes back relative to the body), 1..2 swing
            along = step * (0.5 - u) if u < 1 else step * (-0.5 + (u - 1))
            if n < 0.05: along *= 0.0
            lean.append(along)
        self.s.move(self.ids[0], (*p, 1.16), R); self.s.move(self.ids[1], (*p, 1.60), np.eye(3, dtype=np.float32))
        for i, sg in enumerate((1.0, -1.0)):
            foot = p + h * lean[i] + side * sg * 0.10
            mid = p + h * 0.5 * lean[i] + side * sg * 0.10
            hand = p - h * 0.35 * lean[i] + side * sg * 0.26
            leg, shoe, arm = self.ids[2 + 3 * i: 5 + 3 * i]
            self.s.move(leg, (*(0.5 * (mid + foot)), 0.47), np.eye(3, dtype=np.float32))
            self.s.move(shoe, (*(foot + 0.06 * h), 0.045), R)
            self.s.move(arm, (*hand, 1.10), np.eye(3, dtype=np.float32))


def pose(t, move):
    """IMU pose; move(t) -> x, y, yaw[, dz, roll, pitch]"""
    m = np.zeros(6); q = np.asarray(move(t), float); m[:len(q)] = q
    B = np.eye(4); B[:3, :3] = rot("z", m[2]) @ rot("y", m[5]) @ rot("x", m[4]); B[:3, 3] = m[0], m[1], 0.75 + m[3]
    return B @ np.asarray(g1.T_BODY_IMU), np.array([m[0], m[1], 0.0])


class Poses:
    def __init__(self, move): self.move = move
    def at(self, t):
        t = np.asarray(t); knots = np.linspace(t[0], t[-1], 11); Ts = [pose(k, self.move)[0] for k in knots]
        i = np.clip(np.searchsorted(knots, t, "right") - 1, 0, 10); i = np.clip(np.round((t - knots[0]) / (knots[1] - knots[0])).astype(int), 0, 10)
        P = np.array([T[:3, 3] for T in Ts]); R = np.array([T[:3, :3] for T in Ts])
        return R[i], np.column_stack([np.interp(t, knots, P[:, k]) for k in range(3)])


def scan(lidar, scene, poses, t_end):
    """As Mid360.scan, undistorted into the world with the true poses, plus the primitive of every return."""
    t0 = t_end - lidar.period
    rel = (np.arange(lidar.points) + 0.5) * lidar.period / lidar.points
    d = lidar.directions(t0 + rel)
    R, p = poses.at(t0 + rel)
    o = np.einsum("nij,j->ni", R, X[:3, 3]) + p
    noisy = d + lidar.rng.normal(0, lidar.angle_sigma, d.shape); noisy /= np.linalg.norm(noisy, axis=1, keepdims=True)
    r, prim, _ = scene.cast(o.astype(np.float32), np.einsum("nij,nj->ni", R, noisy @ X[:3, :3].T).astype(np.float32), lidar.max_range)
    r = r + lidar.rng.normal(0, lidar.range_sigma, len(r))
    ok = np.isfinite(r) & (r > 0.1) & (lidar.rng.random(len(r)) > lidar.dropout)
    q = o + np.einsum("nij,nj->ni", R, d @ X[:3, :3].T) * np.where(np.isfinite(r), r, 0)[:, None]
    return q[ok].astype(np.float32), np.asarray(prim)[ok]


def simulate(world, people, seconds, move=lambda t: (0, 0, 0), seed=0, config=None, every=None, error=None):
    """Yields dict per scan. `error(t)`: (dx, dy, dyaw) error of the estimated pose, applied to points, origin and foot."""
    lidar = Mid360(np.random.default_rng(seed)); m = _core.LocalMap(config or g1.core_config().local_map)
    scene, _ = world.scene(); bodies = [Body(scene, w, i) for i, w in enumerate(people)]; own = {}
    for i, b in enumerate(bodies):
        for k in b.ids: own[k] = i
    poses = Poses(move); s = np.asarray(move(0.0), float); m.assume_free(s[0], s[1], 1.0, 0.0)
    for k in range(1, int(round(seconds / lidar.period))):
        t = k * lidar.period
        for b in bodies: b.place(t)
        xyz, prim = scan(lidar, scene, poses, t)
        T, foot = pose(t, move); origin = (T @ X)[:3, 3]
        if error is not None:
            dx, dy, da = error(t); c, sn = np.cos(da), np.sin(da); Rz = np.array([[c, -sn, 0], [sn, c, 0], [0, 0, 1]])
            f = lambda q: (np.asarray(q, float) - foot) @ Rz.T + foot + [dx, dy, 0]
            xyz, origin, foot2 = f(xyz).astype(np.float32), f(origin), foot + [dx, dy, 0]
        else: foot2 = foot
        st = m.update(t, xyz, origin, foot2)
        who = np.array([own.get(int(q), -1) for q in np.unique(prim)]); lut = dict(zip(np.unique(prim).tolist(), who.tolist()))
        yield dict(t=t, m=m, xyz=xyz, prim=prim, who=np.array([lut[int(q)] for q in prim]) if len(bodies) else np.full(len(prim), -1), st=st, people=[w.at(t) for w in people], vel=[w.vel(t) for w in people], eye=origin, foot=foot2)


def mask(m):
    """(set of world cells that are obstacles) as a boolean image over a fixed window -12.8 .. 12.8 m"""
    s = np.asarray(m.state) == 2; o = np.round(np.asarray(m.grid_origin) / CELL).astype(int)
    out = np.zeros((640, 640), bool); iy, ix = np.nonzero(s); a, b = iy + o[1] + 320, ix + o[0] + 320
    ok = (a >= 0) & (a < 640) & (b >= 0) & (b < 640); out[a[ok], b[ok]] = True
    return out


def centres(img):
    iy, ix = np.nonzero(img); return np.column_stack([ix - 320, iy - 320]) * CELL + 0.5 * CELL


def counted(k):
    """What the navigator takes as somebody who moves."""
    v = float(np.linalg.norm(k.velocity)); return (HAS_WALKS and k.walks) or (k.hits >= 2 and v > 0.21)


def cover(f, i):
    """(distance of the nearest counted track to person i, obstacle cells within 0.3 m of him)"""
    p = f["people"][i]; t = f["t"]
    d = min((float(np.linalg.norm(k.position + k.velocity * (t - k.t) - p)) for k in f["m"].tracks if counted(k)), default=9.0)
    q = centres(mask(f["m"])); return d, int((np.linalg.norm(q - p, axis=1) < 0.30).sum())


def hall(half=6.0) -> World:
    return World(name="hall").floor(-8, -8, 8, 8).wall(-half, -5, half, -5).wall(-half, 5, half, 5)
