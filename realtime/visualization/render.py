"""Software point renderer for coloured maps (reports, tests and headless machines)."""
from __future__ import annotations

import numpy as np


def linear_to_srgb8(rgb: np.ndarray) -> np.ndarray:
    x = np.clip(rgb, 0, 1)
    s = np.where(x <= 0.0031308, 12.92 * x, 1.055 * np.power(x, 1 / 2.4) - 0.055)
    return np.clip(s * 255 + 0.5, 0, 255).astype(np.uint8)


def splat(uv: np.ndarray, depth: np.ndarray, color: np.ndarray, size: np.ndarray, shape: tuple[int, int],
          background=(24, 22, 20)) -> tuple[np.ndarray, np.ndarray]:
    """Painter-style splatting of square points. `color` is BGR uint8, `size` the edge in pixels."""
    h, w = shape
    image = np.full((h, w, 3), background, np.uint8)
    zbuf = np.full((h, w), np.inf, np.float32)
    half = np.clip(np.ceil(size / 2).astype(int), 0, 12)
    u, v = np.floor(uv[:, 0]).astype(int), np.floor(uv[:, 1]).astype(int)
    for r in np.unique(half):
        m = half == r
        for dv in range(-r, r + 1):
            for du in range(-r, r + 1):
                x, y = u[m] + du, v[m] + dv
                ok = (x >= 0) & (x < w) & (y >= 0) & (y < h)
                x, y, z, c = x[ok], y[ok], depth[m][ok], color[m][ok]
                order = np.argsort(-z, kind="stable")  # nearest is written last
                x, y, z, c = x[order], y[order], z[order], c[order]
                closer = z < zbuf[y, x]
                zbuf[y[closer], x[closer]] = z[closer]
                image[y[closer], x[closer]] = c[closer]
    return image, zbuf


def look_at(eye, target, up=(0, 0, 1)) -> np.ndarray:
    """T_world_cam with the camera at `eye`, z forward, y down."""
    eye, target, up = (np.asarray(a, float) for a in (eye, target, up))
    f = target - eye
    f /= np.linalg.norm(f)
    r = np.cross(f, up)
    r /= np.linalg.norm(r)
    T = np.eye(4)
    T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = r, np.cross(f, r), f, eye
    return T


def render_map(xyz: np.ndarray, rgb_linear: np.ndarray, T_world_cam: np.ndarray, K: np.ndarray, shape: tuple[int, int],
               voxel: float = 0.05, max_range: float = 60.0, uv_function=None) -> tuple[np.ndarray, np.ndarray]:
    T = np.linalg.inv(T_world_cam)
    p = (xyz @ T[:3, :3].T + T[:3, 3]).astype(np.float32)
    ok = (p[:, 2] > 0.1) & (np.linalg.norm(p, axis=1) < max_range)
    p, c = p[ok], linear_to_srgb8(rgb_linear[ok])[:, ::-1]
    if uv_function is None:
        uv = np.column_stack([K[0, 0] * p[:, 0] / p[:, 2] + K[0, 2], K[1, 1] * p[:, 1] / p[:, 2] + K[1, 2]])
    else:
        uv = uv_function(p)
    ok = np.isfinite(uv[:, 0])
    return splat(uv[ok], p[ok, 2], c[ok], voxel * K[0, 0] / p[ok, 2], shape)
