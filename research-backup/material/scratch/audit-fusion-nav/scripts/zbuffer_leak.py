"""Can LiDAR points alone decide visibility? Repository z-buffer rule versus exact ray casting. Synthetic scene, 8 views."""
import sys
import numpy as np
from scipy.ndimage import minimum_filter
from scene import *
c, R = path(40); ids = range(2, 40, 5)
def stats(xyz, stride, rule):
    acc = np.zeros(4); near = np.zeros(4)
    for i in ids:
        p = (xyz - c[i]) @ R[i]; z = p[:, 2]
        with np.errstate(divide="ignore", invalid="ignore"): uv = p[:, :2] / z[:, None] * F + [W/2, H/2]
        rng_ = np.linalg.norm(xyz - c[i], axis=1)
        r = np.flatnonzero((z > .6) & (uv[:, 0] >= 2) & (uv[:, 0] < W-2) & (uv[:, 1] >= 2) & (uv[:, 1] < H-2) & (rng_ < 7.5))
        d = xyz[r] - c[i]; t, fc = cast(c[i], d); L = np.linalg.norm(d, axis=1)
        vis = t > 1 - .04 / L; hid = t * L < L - .15      # clearly behind by more than 15 cm
        ok = rule(uv[r], z[r], stride)
        acc += [vis.sum(), (vis & ~ok).sum(), hid.sum(), (hid & ok).sum()]
        q = hid & (t * L < 2.5); near += [0, 0, q.sum(), (q & ok).sum()]
    return acc, near
def repo(uv, z, stride, size=3, tol=.08):
    h, w = H // stride, W // stride
    x, y = np.rint(uv / stride).astype(int).T; x = np.minimum(x, w-1); y = np.minimum(y, h-1)
    front = np.full((h, w), np.inf); np.minimum.at(front, (y, x), z)
    return z <= minimum_filter(front, size=size)[y, x] + tol
def splat(uv, z, stride, s=.03, slope=True):
    """Each return covers a square of side ~1.5 s; compare with an incidence-aware tolerance."""
    h, w = H // stride, W // stride
    x, y = np.rint(uv / stride).astype(int).T; x = np.minimum(x, w-1); y = np.minimum(y, h-1)
    rad = np.minimum(np.ceil(F / stride * .75 * s / z).astype(int), 8)
    buf = np.full((h, w), np.inf)
    for a in range(-rad.max(), rad.max() + 1):
        for b in range(-rad.max(), rad.max() + 1):
            m = np.maximum(abs(a), abs(b)) <= rad
            yy, xx = y[m] + a, x[m] + b; q = (yy >= 0) & (yy < h) & (xx >= 0) & (xx < w)
            np.minimum.at(buf, (yy[q], xx[q]), z[m][q])
    # tolerance grows with the depth step a splat radius spans on a floor-like surface: z^2/(f h) * rad
    tol = .08 + (np.minimum(z * z / (F / stride * 1.3) * rad, .35) if slope else 0)
    return z <= buf[y, x] + tol
print("rule                               spacing stride | visible wrongly rejected | clearly occluded (>15 cm) wrongly accepted | same, occluder closer than 2.5 m")
for sp in (.025, .05, .10):
    xyz, _, _ = surface_points(sp, .008, seed=2)
    for st in (1, 2):
        for name, rule in (("repo 3x3 min + 8 cm", repo), ("5x5 min + 8 cm", lambda u, z, s: repo(u, z, s, 5)), ("splat 1.5s + incidence tol", lambda u, z, s, sp=sp: splat(u, z, s, sp))):
            a, n = stats(xyz, st, rule)
            print(f"{name:34s} {100*sp:5.1f}cm {st:5d}  | {a[1]/a[0]:23.1%}  | {a[3]/a[2]:41.1%} | {n[3]/max(n[2],1):.1%}", flush=True)
