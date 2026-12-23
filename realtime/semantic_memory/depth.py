"""Metric depth for image patches from accumulated LiDAR points.

A vision transformer describes an image in patches (32 px for Qwen3.5-VL). To place such a patch in the
map it needs one metric point. This module renders the points of the last seconds, or the voxels of a map,
into the view at the exposure time, removes hidden points with a z-buffer and picks one measured point per
patch. The pose has to be the camera pose at the exposure time and the points have to be in the same frame.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field

import numpy as np

from realtime import _core
from realtime.geometry import inv, make, transform
from realtime.sensors.camera_utils import core_camera
from realtime.sensors.types import CameraModel

# Camera optical axes (x right, y down, z forward) in a forward-left-up camera frame.
R_FLU_RDF = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])


@dataclass
class ViewConfig:
    width: int = 640
    height: int = 480
    hfov_deg: float = 90.0
    level: str = "roll"              # none | roll | full: rotation removed from the rendered view
    patch: int = 32
    min_image_share: float = 0.6     # share of a patch that must be covered by the real image


@dataclass
class PatchDepthConfig:
    min_depth: float = 0.35          # [m]
    max_depth: float = 12.0          # [m]
    zbuffer_px: int = 8              # z-buffer cell on the canvas [px]
    splat: float = 0.05              # radius a point covers in the z-buffer, about the point spacing [m]
    max_splat_cells: int = 3
    occlusion_abs: float = 0.12      # a point this far behind the front surface is hidden [m]
    occlusion_rel: float = 0.04      # plus this share of the depth
    band_abs: float = 0.15           # points around the median that count as the same surface [m]
    band_rel: float = 0.05
    min_points: int = 1


@dataclass
class View:
    """Distortion-free pinhole image rendered from a real camera, with its pose."""

    image: np.ndarray                # BGR uint8, canvas size
    K: np.ndarray
    T_ref_view: np.ndarray           # optical axes (x right, y down, z forward)
    patch_valid: np.ndarray          # (rows, cols) patches backed by real pixels
    patch: int
    t: float = 0.0

    @property
    def T_ref_flu(self) -> np.ndarray:
        """Camera-to-reference pose with x forward, y left, z up, the convention of LingBot-Navi."""
        return self.T_ref_view @ make(R_FLU_RDF.T)


@dataclass
class PatchDepth:
    depth: np.ndarray                # (rows, cols) along the optical axis, NaN without a measurement
    points: np.ndarray               # (rows, cols, 3) measured point in the reference frame, NaN if none
    count: np.ndarray                # visible points per patch
    spread: np.ndarray               # interquartile range of the visible depths [m], large on object borders
    valid: np.ndarray
    projected: int = 0
    hidden: int = 0

    @property
    def coverage(self) -> float:
        return float(self.valid.mean())


def level_rotation(R_ref_cam: np.ndarray, mode: str) -> np.ndarray:
    """R_cam_view for a view that looks where the camera looks but has no roll (or no roll and no pitch)."""
    if mode == "none":
        return np.eye(3)
    f = R_ref_cam[:, 2].copy()
    if mode == "full":
        f[2] = 0.0
    elif mode != "roll":
        raise ValueError(f"unknown level mode {mode!r}")
    n = np.linalg.norm(f)
    right = np.cross(f / max(n, 1e-9), [0.0, 0.0, 1.0])
    if n < 1e-3 or np.linalg.norm(right) < 0.1:   # looking straight up or down: roll is not defined
        return np.eye(3)
    f /= n
    right /= np.linalg.norm(right)
    return R_ref_cam.T @ np.column_stack([right, np.cross(f, right), f])


def render_view(image: np.ndarray, cam: CameraModel, T_ref_cam: np.ndarray, cfg: ViewConfig | None = None, t: float = 0.0) -> View:
    """Resamples a distorted image into a pinhole canvas. The reference frame must have z up."""
    import cv2

    c = cfg or ViewConfig()
    if c.width % c.patch or c.height % c.patch:
        raise ValueError("the canvas must consist of whole patches")
    f = 0.5 * c.width / np.tan(np.deg2rad(c.hfov_deg) / 2)
    K = np.array([[f, 0, (c.width - 1) / 2], [0, f, (c.height - 1) / 2], [0, 0, 1]])
    R = level_rotation(T_ref_cam[:3, :3], c.level)
    u, v = np.meshgrid(np.arange(c.width), np.arange(c.height))
    rays = np.stack([(u - K[0, 2]) / f, (v - K[1, 2]) / f, np.ones_like(u, float)], -1).reshape(-1, 3)
    uv = core_camera(cam).project((rays @ R.T).astype(np.float32)).reshape(c.height, c.width, 2)
    ok = np.isfinite(uv).all(-1) & (uv >= 0).all(-1) & (uv[..., 0] <= cam.width - 1) & (uv[..., 1] <= cam.height - 1)
    uv = np.where(ok[..., None], uv, -10.0).astype(np.float32)
    # Averaging before the reduction avoids aliasing when the source has more pixels per degree.
    ratio = float(cam.K[0, 0]) / f
    src = cv2.GaussianBlur(image, (0, 0), 0.45 * ratio) if ratio > 1.3 else image
    out = cv2.remap(src, uv[..., 0], uv[..., 1], cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT)
    share = ok.reshape(c.height // c.patch, c.patch, c.width // c.patch, c.patch).mean((1, 3))
    return View(out, K, T_ref_cam @ make(R), share >= c.min_image_share, c.patch, t)


def patch_depth(points_ref: np.ndarray, view: View, cfg: PatchDepthConfig | None = None) -> PatchDepth:
    """One measured point per patch. Points are used as they are; interpolation would invent geometry."""
    c = cfg or PatchDepthConfig()
    h, w = view.image.shape[:2]
    rows, cols = h // view.patch, w // view.patch
    out = PatchDepth(np.full((rows, cols), np.nan, np.float32), np.full((rows, cols, 3), np.nan, np.float32),
                     np.zeros((rows, cols), int), np.full((rows, cols), np.nan, np.float32), np.zeros((rows, cols), bool))
    p = transform(inv(view.T_ref_view), np.asarray(points_ref, np.float32))
    z = p[:, 2]
    near = np.flatnonzero((z > c.min_depth) & (z < c.max_depth))
    z = z[near]
    f = view.K[0, 0]
    u = f * p[near, 0] / z + view.K[0, 2] + 0.5     # pixel edges at integers
    v = view.K[1, 1] * p[near, 1] / z + view.K[1, 2] + 0.5
    m = (u >= 0) & (v >= 0) & (u < w) & (v < h)
    near, z, u, v = near[m], z[m], u[m], v[m]
    if not len(near):
        return out
    out.projected = len(near)

    # Splatted z-buffer: a point hides what lies behind the disc of its spacing.
    s = c.zbuffer_px
    zw, zh = w // s, h // s
    cu, cv = (u / s).astype(int), (v / s).astype(int)
    front = np.full((zh, zw), np.inf, np.float32)
    reach = np.minimum(np.round(c.splat * f / z / s).astype(int), c.max_splat_cells)
    for r in range(int(reach.max()) + 1):
        k = reach >= r
        for dy in range(-r, r + 1):
            for dx in range(-r, r + 1):
                if max(abs(dx), abs(dy)) != r:
                    continue
                x, y = cu[k] + dx, cv[k] + dy
                i = (x >= 0) & (y >= 0) & (x < zw) & (y < zh)
                np.minimum.at(front, (y[i], x[i]), z[k][i])
    visible = z <= front[cv, cu] + c.occlusion_abs + c.occlusion_rel * z
    out.hidden = int((~visible).sum())
    near, z, u, v = near[visible], z[visible], u[visible], v[visible]

    # Per patch: median depth, then the measured point of that surface closest to the patch centre.
    pid = (v / view.patch).astype(int) * cols + (u / view.patch).astype(int)
    order = np.lexsort((z, pid))
    pid, z, u, v, near = pid[order], z[order], u[order], v[order], near[order]
    ids, start, count = np.unique(pid, return_index=True, return_counts=True)
    med = z[start + count // 2]
    spread = z[start + (3 * count) // 4] - z[start + count // 4]
    which = np.repeat(np.arange(len(ids)), count)
    off = np.hypot(u - (pid % cols + 0.5) * view.patch, v - (pid // cols + 0.5) * view.patch)
    off = np.where(np.abs(z - med[which]) <= c.band_abs + c.band_rel * med[which], off, np.inf)
    best = np.lexsort((off, which))[start]
    r, q = ids // cols, ids % cols
    keep = (count >= c.min_points) & view.patch_valid[r, q]
    r, q, best = r[keep], q[keep], best[keep]
    out.depth[r, q] = z[best]
    out.points[r, q] = np.asarray(points_ref, np.float32)[near[best]]
    out.count[r, q] = count[keep]
    out.spread[r, q] = spread[keep]
    out.valid[r, q] = True
    return out


@dataclass
class PointWindow:
    """Points of the last seconds in the odometry frame, thinned to one point per voxel and scan."""

    seconds: float = 3.0
    leaf: float = 0.04
    max_scans: int = 60
    _scans: deque = field(default_factory=deque, repr=False)

    def add(self, t: float, points_odom: np.ndarray) -> None:
        """Leave out points on moving objects, for example with LocalMap.dynamic_index."""
        self._scans.append((t, _core.voxel_filter(np.ascontiguousarray(points_odom, np.float32), self.leaf)))
        while self._scans and (self._scans[0][0] < t - self.seconds or len(self._scans) > self.max_scans):
            self._scans.popleft()

    def around(self, t: float, before: float | None = None, after: float = np.inf) -> np.ndarray:
        before = self.seconds if before is None else before
        parts = [p for s, p in self._scans if t - before <= s <= t + after]
        return np.concatenate(parts) if parts else np.zeros((0, 3), np.float32)
