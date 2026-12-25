"""Synthetic textured office with exact ray casting. Used to exercise sitefusion.paint with known truth. NOT measured data."""
import sys
sys.path.insert(0, "/home/user/G1/fusion")
import numpy as np
from pathlib import Path
from PIL import Image
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

W, H, F = 512, 288, 420.0
K = np.array([[F, 0, W / 2], [0, F, H / 2], [0, 0, 1.0]])
ROOM = np.array([[0, 0, 0], [14.0, 7.0, 2.8]])
# desks, cabinets, a pillar, chair-like small box, thin pole
BOXES = np.array([
    [[3.0, 0.8, 0.0], [5.0, 1.6, 0.75]], [[6.5, 0.8, 0.0], [8.5, 1.6, 0.75]], [[3.0, 5.4, 0.0], [5.0, 6.2, 0.75]],
    [[9.5, 5.8, 0.0], [11.0, 6.4, 2.0]], [[6.8, 5.2, 0.0], [7.2, 5.6, 2.8]], [[10.0, 1.8, 0.0], [10.5, 2.3, 0.9]],
    [[8.0, 4.6, 0.0], [8.05, 4.65, 2.0]], [[12.3, 2.6, 0.0], [12.9, 4.4, 1.2]]])

def texture(p, face, cell=0.18, seed=5):
    """Piecewise-constant colour patches with slight gradients, sRGB float 0..255."""
    a = np.floor(p / cell + 1e-6).astype(np.int64)
    h = (a[:, 0] * 73856093) ^ (a[:, 1] * 19349663) ^ (a[:, 2] * 83492791) ^ (face * 2654435761 + seed)
    h = (h ^ (h >> 13)) * 1274126177 & 0xFFFFFFFF
    base = np.stack([(h >> s) & 255 for s in (0, 8, 16)], 1).astype(float)
    return 40 + base * (180 / 255)

def cast(o, d):
    """First hit of rays (o + t d) with the room interior and boxes. Returns t, face id."""
    n = len(d)
    with np.errstate(divide="ignore", invalid="ignore"):
        inv = 1 / d
        t1, t2 = (ROOM[0] - o) * inv, (ROOM[1] - o) * inv
        far = np.maximum(t1, t2); t = far.min(1); ax = far.argmin(1)
        face = ax * 2 + (d[np.arange(n), ax] > 0)
        for b, box in enumerate(BOXES):
            t1, t2 = (box[0] - o) * inv, (box[1] - o) * inv
            lo, hi = np.minimum(t1, t2), np.maximum(t1, t2)
            near, a = lo.max(1), lo.argmax(1)
            hit = (near <= hi.min(1)) & (near > 1e-6) & (near < t)
            t = np.where(hit, near, t); face = np.where(hit, 10 + 6 * b + a * 2 + (d[np.arange(n), a] > 0), face)
    return t, face

def surface_points(spacing=0.025, noise=0.0, seed=0):
    """One sample per voxel-sized patch on every exposed face, like a voxelised map."""
    rng = np.random.default_rng(seed); out = []; fc = []
    def rect(origin, u, v, face):
        lu, lv = np.linalg.norm(u), np.linalg.norm(v)
        nu, nv = max(1, int(round(lu / spacing))), max(1, int(round(lv / spacing)))
        a, b = np.meshgrid(np.arange(nu), np.arange(nv), indexing="ij")
        a = (a.ravel() + rng.random(a.size)) / nu; b = (b.ravel() + rng.random(b.size)) / nv
        out.append(origin + a[:, None] * u + b[:, None] * v); fc.append(np.full(a.size, face))
    def box(lo, hi, base, room=False):
        e = hi - lo
        for ax in range(3):
            i, j = [k for k in range(3) if k != ax]
            u = np.zeros(3); v = np.zeros(3); u[i] = e[i]; v[j] = e[j]
            for side in (0, 1):
                if not room and ax == 2 and side == 0: continue
                o = lo.copy();
                if side: o[ax] = hi[ax]
                # face id must match the ray direction convention used in cast()
                rect(o, u, v, base + ax * 2 + (side if room else 1 - side))
    box(ROOM[0].copy(), ROOM[1].copy(), 0, True)
    for b, bb in enumerate(BOXES): box(bb[0].copy(), bb[1].copy(), 10 + 6 * b)
    p = np.concatenate(out); f = np.concatenate(fc)
    col = texture(p, f)
    if noise: p = p + rng.normal(0, noise, p.shape)
    return p, f, col

def look(yaw, pitch_down, roll=0.0):
    """Camera (x right, y down, z forward) to Z-up world."""
    base = np.array([[0, 0, 1.0], [-1, 0, 0], [0, -1, 0]])
    return Rotation.from_euler("ZYX", [yaw, pitch_down, roll]).as_matrix() @ base

def path(n=40, x0=1.0, x1=8.5, y=3.4, h=1.5, pitch=np.deg2rad(12)):
    s = np.linspace(0, 1, n)
    c = np.c_[x0 + (x1 - x0) * s, y + 0.25 * np.sin(6 * s), np.full(n, h) + 0.02 * np.sin(40 * s)]
    R = np.stack([look(0.35 * np.sin(5 * t), pitch) for t in s])
    return c, R

PIX = np.stack(np.meshgrid(np.arange(W), np.arange(H)), -1).reshape(-1, 2)
RAY = np.c_[PIX, np.ones(len(PIX))] @ np.linalg.inv(K).T

def render(c, R):
    d = RAY @ R.T
    t, face = cast(c, d)           # RAY has z=1 so t is axial depth
    p = c + d * t[:, None]
    return t.reshape(H, W), texture(p, face).reshape(H, W, 3), face.reshape(H, W)

def expose(srgb, ev):
    """Scale in linear light, clip, re-encode."""
    x = srgb / 255.0
    lin = np.where(x <= .04045, x / 12.92, ((x + .055) / 1.055) ** 2.4) * 2.0 ** ev
    lin = np.clip(lin, 0, 1)
    return 255 * np.where(lin <= .0031308, lin * 12.92, 1.055 * lin ** (1 / 2.4) - .055)

class Fake:
    """The attributes sitefusion.paint reads from Dataset."""
    def __init__(self, folder, xyz, c, R, depth, images, tol=.06, jump=.12):
        self.folder = Path(folder); self.folder.mkdir(parents=True, exist_ok=True)
        self.xyz = xyz; self.centres = c; self.rot = R; self.k = np.repeat(K[None], len(c), 0)
        self.w, self.h, self.step = W, H, 1; self.mapping = None; self.conf = None; self.qmin = 0.0
        self.depth = depth; self.tol, self.jump = tol, jump; self.ok = np.ones(len(c), bool)
        self.cfg = dict(site="synthetic", map_id="synthetic")
        self.tree = cKDTree(xyz)
        for i, im in enumerate(images): Image.fromarray(np.clip(np.rint(im), 0, 255).astype(np.uint8)).save(self.frame_path(i + 1), quality=95)
    def frame_path(self, f): return self.folder / f"{f:04d}.jpg"
    def project(self, i, points):
        p = (points - self.centres[i]) @ self.rot[i] @ self.k[i].T
        with np.errstate(divide="ignore", invalid="ignore"): return p[..., :2] / p[..., 2:], p[..., 2]
