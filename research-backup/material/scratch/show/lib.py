"""Surface splatting for pictures: every voxel is a soft disc of its own size; what lies behind the first surface does not shine through."""
import cv2, numpy as np
from realtime.visualization.render import linear_to_srgb8, look_at

BG = (5, 19, 30)                                        # RGB, dark blue of the other pictures of this repository

def normals(xyz, k=12):
    from scipy.spatial import cKDTree
    i = cKDTree(xyz).query(xyz, k=k, workers=2)[1]
    q = xyz[i] - xyz[i].mean(1, keepdims=True)
    return np.linalg.eigh(np.einsum("nij,nik->njk", q, q))[1][:, :, 0]

def tint(xyz, normal, eye, lo=(10, 52, 70), hi=(96, 232, 212)):
    d = eye - xyz; d /= np.linalg.norm(d, axis=1, keepdims=True)
    s = np.clip(0.18 + 0.62 * np.abs((normal * d).sum(1)) + 0.2 * np.abs(normal[:, 2]), 0, 1)[:, None]
    return (np.array(lo) * (1 - s) + np.array(hi) * s).astype(np.float32)

def pinhole(shape, fov_deg):
    f = shape[1] / 2 / np.tan(np.radians(fov_deg) / 2)
    return f, lambda p: np.column_stack([f * p[:, 0] / p[:, 2] + shape[1] / 2, f * p[:, 1] / p[:, 2] + shape[0] / 2])

def render(xyz, color, T, project, f, shape, voxel, fat=1.0, far=80.0, bg=BG, slack=2.0, largest=14, near=0.3, weight=None):
    """color: RGB 0..255. Returns the picture (RGB, float) and the depth of the first surface."""
    h, w = shape
    Ti = np.linalg.inv(T)
    p = (xyz @ Ti[:3, :3].T + Ti[:3, 3]).astype(np.float32)
    r = np.linalg.norm(p, axis=1)
    ok = (p[:, 2] > 0.02) & (r > near) & (r < far)
    p, r, c = p[ok], r[ok], np.asarray(color, np.float32)[ok]
    a = np.ones(len(r), np.float32) if weight is None else np.asarray(weight, np.float32)[ok]
    uv = project(p)
    size = fat * voxel * f / r                          # edge of a voxel in pixels
    ok = np.isfinite(uv).all(1) & (uv[:, 0] > -20) & (uv[:, 0] < w + 20) & (uv[:, 1] > -20) & (uv[:, 1] < h + 20)
    uv, r, c, size, a = uv[ok], r[ok], c[ok], size[ok], a[ok]
    sigma = np.maximum(0.55 * size, 0.55)
    half = np.clip(np.ceil(1.9 * sigma).astype(int), 1, largest)
    iu, iv = np.floor(uv[:, 0]).astype(int), np.floor(uv[:, 1]).astype(int)
    z = np.full(h * w, np.inf, np.float32)
    groups = [(k, np.flatnonzero(half == k)) for k in np.unique(half)]
    def each(core):
        for k, m in groups:
            for dv in range(-k, k + 1):
                for du in range(-k, k + 1):
                    x, y = iu[m] + du, iv[m] + dv
                    d2 = ((x + 0.5 - uv[m, 0]) ** 2 + (y + 0.5 - uv[m, 1]) ** 2) / sigma[m] ** 2
                    q = (x >= 0) & (x < w) & (y >= 0) & (y < h) & (d2 < core)
                    if q.any():
                        yield m[q], y[q] * w + x[q], d2[q]
    for m, at, _ in each(1.2):
        np.minimum.at(z, at, r[m])
    V, W, C = np.zeros(h * w), np.zeros(h * w), np.zeros((h * w, 3))   # V: covered, W: weight of the colours
    for m, at, d2 in each(3.6):
        q = r[m] < z[at] + slack * voxel + 0.004 * r[m]
        m, at, g = m[q], at[q], np.exp(-0.5 * d2[q])
        V += np.bincount(at, g, h * w)
        g = g * a[m]
        W += np.bincount(at, g, h * w)
        for j in range(3):
            C[:, j] += np.bincount(at, g * c[m, j], h * w)
    a = np.clip(V / 0.55, 0, 1)[:, None]
    im = C / np.maximum(W, 1e-12)[:, None] * a + np.array(bg, float) * (1 - a)
    return im.reshape(h, w, 3), z.reshape(h, w)

def save(path, im, quality=92):
    im = np.clip(im + 0.5, 0, 255).astype(np.uint8)[:, :, ::-1]
    cv2.imwrite(path, im, [cv2.IMWRITE_JPEG_QUALITY, quality])
