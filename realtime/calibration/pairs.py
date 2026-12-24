"""Photometric calibration from keyframe pairs that see the same LiDAR points from different poses.

Why not the colour map: a map that is painted with the calibration under test follows its errors. The
normal equations of ColorMap contain only the derivative of the current view; the derivative of the map
colour is missing, so the estimate hardly reacts to a constant error although its formal covariance is
tiny (measured, see docs/realtime/calibration.md). Here both views are differentiated:

    r = L_b(pi(T_b X)) - L_a(pi(T_a X)),     J = J_b - J_a

Views from nearly the same pose cancel in J and contribute no information, as they should.

J is needed twice in H = J'WJ, and image gradients are noisy. Squaring one noisy gradient adds its variance
to H: steps become too short and directions that are not observable look well constrained. H is therefore
the product of two Jacobians whose gradients come from different images (an instrumental-variable estimate).
It is symmetrised and may have negative eigenvalues in unobservable directions; the solver drops those.

L is the logarithm of the intensity minus its local mean. That removes exposure and lens shading, which
are additive in the logarithm and smooth. Both views are sampled at the pyramid level where a pixel
covers the same length on the surface.
"""
from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass, field

import cv2
import numpy as np

from realtime.calibration.state import CameraCalibration
from realtime.geometry import inv
from realtime.sensors.camera_utils import camera_motion, core_camera
from realtime.sensors.types import CameraModel

MAX_LEVEL = 5


@dataclass
class PairConfig:
    points: int = 1200                # per keyframe and level
    bin_px: int = 24                  # selection grid at full resolution, spreads the points over the image
    highpass_sigma: float = 4.0       # [px of the level]
    max_range: float = 10.0           # [m]
    min_depth: float = 0.4            # [m]
    zbuffer_shrink: int = 8
    occlusion_margin: float = 0.12    # [m], plus occlusion_slope * depth
    occlusion_slope: float = 0.03
    max_scale_ratio: float = 2.5      # between the distances of the two views
    min_common: int = 80
    min_angle: float = 0.10           # a pair needs this much rotation [rad] ...
    min_distance: float = 0.25        # ... or this much translation [m]
    max_partners: int = 4             # per keyframe, the ones with the largest view change that still overlap
    points_per_sample: float = 10.0   # neighbouring points share image content; this many count as one
    min_sigma: float = 0.02           # floor of the residual noise, log intensity


@dataclass
class Keyframe:
    t: float                          # image stamp, camera clock
    cloud: np.ndarray                 # world points around the exposure time
    levels: list = field(repr=False)  # high-passed log intensity
    partners: list = field(default_factory=list)
    T_wc: np.ndarray | None = None
    zbuf: np.ndarray | None = None
    points: np.ndarray | None = None  # selected world points


@dataclass
class PairSums:
    a: int
    b: int
    H: np.ndarray
    b_vec: np.ndarray
    noise: np.ndarray  # what gradient noise alone could contribute to H (one standard deviation)
    count: int
    rms: float
    mismatch: float    # rms beyond the noise relative to two unrelated image patches: 1 = the views do not match at all


def spread(x: np.ndarray) -> float:
    """Robust standard deviation about the median."""
    return 1.4826 * float(np.median(np.abs(x - np.median(x))))


def pyramid(gray: np.ndarray, highpass_sigma: float) -> list[np.ndarray | None]:
    """Level 0 stays empty: no estimate uses it, and it would take three quarters of the memory of a keyframe."""
    im, out = np.log(gray.astype(np.float32) + 4.0), [None]
    for _ in range(MAX_LEVEL):
        im = cv2.resize(im, (im.shape[1] // 2, im.shape[0] // 2), interpolation=cv2.INTER_AREA)
        out.append(im - cv2.GaussianBlur(im, (0, 0), highpass_sigma))
    return out


def thin(points: np.ndarray, cell: float) -> np.ndarray:
    """One point per voxel."""
    k = np.floor(points / cell).astype(np.int64)
    k -= k.min(0)
    n = k.max(0) + 1
    return points[np.unique((k[:, 0] * n[1] + k[:, 1]) * n[2] + k[:, 2], return_index=True)[1]]


class PairCalibrator:
    """Holds keyframes and evaluates the normal equations at a given calibration.

    `motion_source` needs state_at(t), as _core.Lio has, and must cover the stamps of all keyframes. A keyframe without
    a pose contributes nothing, so a history that is too short looks like a lack of motion: the tracker needs
    TrackerConfig.window."""

    def __init__(self, cam: CameraModel, motion_source, config: PairConfig | None = None):
        self.cam, self.motion, self.cfg = cam, motion_source, config or PairConfig()
        self.core = core_camera(cam)
        self.f = 0.5 * (cam.K[0, 0] + cam.K[1, 1])
        self.keyframes: list[Keyframe] = []
        self._linked = 0

    def add(self, image: np.ndarray, t: float, cloud: np.ndarray) -> int:
        if image.shape[:2] != (self.cam.height, self.cam.width):
            raise ValueError(f"image of {image.shape[1]}x{image.shape[0]} for a camera model of {self.cam.width}x{self.cam.height}")
        if self.keyframes and t <= self.keyframes[-1].t:
            raise ValueError("keyframes have to be added in time order")
        gray = image if image.ndim == 2 else cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        self.keyframes.append(Keyframe(float(t), np.asarray(cloud, np.float32), pyramid(gray, self.cfg.highpass_sigma)))
        return len(self.keyframes) - 1

    def drop_before(self, t: float) -> None:
        n = sum(k.t < t for k in self.keyframes)
        self.keyframes = self.keyframes[n:]
        for k in self.keyframes:
            k.partners = [j - n for j in k.partners if j >= n]
        self._linked = max(0, self._linked - n)

    # -- geometry -------------------------------------------------------------------------------------------------

    def _view(self, k: Keyframe, calib: CameraCalibration):
        return camera_motion(self.motion, calib.apply(self.cam), k.t + calib.time_offset)

    def _project(self, view, calib: CameraCalibration, X: np.ndarray):
        """Camera-frame points, their apparent velocity, pixels (NaN when not imaged) and readout phase."""
        T, w, v, _ = view
        p = (X - T[:3, 3].astype(np.float32)) @ T[:3, :3].astype(np.float32)
        dp = -(np.cross(w, p) + v).astype(np.float32)
        uv = self.core.project(p)
        phase = uv[:, 1] / self.cam.height - 0.5
        if calib.readout:
            for _ in range(2):
                q = p + dp * (np.nan_to_num(phase) * calib.readout)[:, None].astype(np.float32)
                uv = self.core.project(q)
                phase = uv[:, 1] / self.cam.height - 0.5
            p = q
        return p, dp, uv, phase

    def _prepare(self, i: int, calib: CameraCalibration, level: int) -> bool:
        """Depth buffer and point selection of one keyframe."""
        c, k = self.cfg, self.keyframes[i]
        view = self._view(k, calib)
        k.T_wc = k.points = None
        if view is None:
            return False
        k.T_wc = view[0]
        p, _, uv, _ = self._project(view, calib, k.cloud)
        ok = np.isfinite(uv[:, 0]) & (p[:, 2] > c.min_depth) & ((p ** 2).sum(1) < c.max_range ** 2)
        X, z, uv = k.cloud[ok], p[ok, 2], uv[ok]
        s = c.zbuffer_shrink
        w = self.cam.width // s + 1
        cell = (uv[:, 1] // s).astype(int) * w + (uv[:, 0] // s).astype(int)
        zb = np.full((self.cam.height // s + 1) * w, np.inf, np.float32)
        np.minimum.at(zb, cell, z)
        k.zbuf = zb
        vis = z < zb[cell] + c.occlusion_margin + c.occlusion_slope * z
        X, uv = X[vis], uv[vis]
        gx, gy, _, inside = self._sample(k, uv, np.full(len(uv), level))
        g = np.where(inside, np.hypot(gx, gy), 0)
        # Best point of every image bin first, then the second best, and so on.
        b = c.bin_px * (1 << max(0, level - 1))
        bins = (uv[:, 1] // b).astype(int) * 10000 + (uv[:, 0] // b).astype(int)
        order = np.lexsort((-g, bins))
        sb = bins[order]
        start = np.r_[0, np.nonzero(np.diff(sb))[0] + 1]
        rank = np.arange(len(sb)) - np.repeat(start, np.diff(np.r_[start, len(sb)]))
        pick = order[np.argsort(rank, kind="stable")][:c.points]
        k.points = X[pick[g[pick] > 0]]
        return len(k.points) >= c.min_common

    def _sample(self, k: Keyframe, uv: np.ndarray, level: np.ndarray):
        """Gradient per full-resolution pixel and value of the filtered image."""
        n = len(uv)
        gx, gy, val = np.zeros(n, np.float32), np.zeros(n, np.float32), np.zeros(n, np.float32)
        inside = np.zeros(n, bool)
        for l in np.unique(level):
            m = np.nonzero(level == l)[0]
            im, s = k.levels[l], 1.0 / (1 << int(l))
            x, y = ((uv[m] + 0.5) * s - 0.5).astype(np.float32).T
            ok = (x > 1) & (y > 1) & (x < im.shape[1] - 2) & (y < im.shape[0] - 2)
            m, x, y = m[ok], x[ok], y[ok]
            if len(m) == 0:
                continue
            # cv2.remap wants 2-D maps below 32768 rows.
            at = lambda a, b: np.concatenate([cv2.remap(im, a[q:q + 30000, None], b[q:q + 30000, None], cv2.INTER_LINEAR)[:, 0]
                                              for q in range(0, len(a), 30000)])
            val[m] = at(x, y)
            gx[m] = (at(x + 1, y) - at(x - 1, y)) * 0.5 * s
            gy[m] = (at(x, y + 1) - at(x, y - 1)) * 0.5 * s
            inside[m] = True
        return gx, gy, val, inside

    def _surface_gradient(self, p, gx, gy) -> np.ndarray:
        """Derivative of the sampled intensity with respect to the camera-frame position of the point."""
        n, h = len(p), 2e-3 * p[:, 2]
        q = np.repeat(p[None], 6, 0)
        for c in range(3):
            q[2 * c, :, c] -= h
            q[2 * c + 1, :, c] += h
        uv = self.core.project(q.reshape(-1, 3)).reshape(6, n, 2)
        return np.stack([(gx * (uv[2 * c + 1, :, 0] - uv[2 * c, :, 0]) + gy * (uv[2 * c + 1, :, 1] - uv[2 * c, :, 1])) / (2 * h)
                         for c in range(3)], 1)

    @staticmethod
    def _chain(gp, p, dp, phase) -> np.ndarray:
        """p' = Exp(d)^-1 p, so dp/dtheta = [p]x and dp/drho = -I."""
        gdp = (gp * dp).sum(1)
        return np.column_stack([np.cross(gp, p), -gp, gdp, gdp * phase])

    # -- pairs ----------------------------------------------------------------------------------------------------

    def link(self, calib: CameraCalibration, level: int = 1) -> None:
        """Chooses partners for keyframes added since the last call."""
        c = self.cfg
        for i in range(self._linked, len(self.keyframes)):
            k = self.keyframes[i]
            if not self._prepare(i, calib, level):
                continue
            score = []
            for j in range(i):
                o = self.keyframes[j]
                if o.T_wc is None or o.zbuf is None:
                    continue
                D = inv(o.T_wc) @ k.T_wc
                ang = np.arccos(np.clip((np.trace(D[:3, :3]) - 1) / 2, -1, 1))
                dist = np.linalg.norm(D[:3, 3])
                if ang < c.min_angle and dist < c.min_distance:
                    continue
                uv = self.core.project((k.points[::8] - o.T_wc[:3, 3].astype(np.float32)) @ o.T_wc[:3, :3].astype(np.float32))
                common = np.isfinite(uv[:, 0]).mean()
                if common > 0.15:
                    score.append((min(common, 0.5) * min(1.0, ang / 0.5 + dist / 1.5), j))
            k.partners = [j for _, j in sorted(score, reverse=True)[:c.max_partners]]
        self._linked = len(self.keyframes)

    def residuals(self, i: int, j: int, calib: CameraCalibration, level: int, jacobian: bool = True):
        """Points of keyframe i compared in both views. Returns (r, Ja, Jb, spread of unrelated patches) or None."""
        c, a, b = self.cfg, self.keyframes[i], self.keyframes[j]
        va, vb = self._view(a, calib), self._view(b, calib)
        if va is None or vb is None or a.points is None or b.zbuf is None:
            return None
        pa, da, ua, fa = self._project(va, calib, a.points)
        pb, db, ub, fb = self._project(vb, calib, a.points)
        ok = np.isfinite(ua[:, 0]) & np.isfinite(ub[:, 0]) & (pb[:, 2] > c.min_depth) & (pa[:, 2] > c.min_depth)
        ratio = pb[:, 2] / np.maximum(pa[:, 2], 1e-3)
        ok &= (ratio < c.max_scale_ratio) & (ratio > 1 / c.max_scale_ratio) & ((pb ** 2).sum(1) < c.max_range ** 2)
        if ok.sum() < c.min_common:
            return None
        pa, da, ua, fa, pb, db, ub, fb, ratio = (x[ok] for x in (pa, da, ua, fa, pb, db, ub, fb, ratio))
        s = c.zbuffer_shrink
        zb = b.zbuf[(ub[:, 1] // s).astype(int) * (self.cam.width // s + 1) + (ub[:, 0] // s).astype(int)]
        shift = np.log2(ratio)  # > 0: b is farther, so a needs the coarser level
        la = np.clip(level + np.round(np.maximum(shift, 0)), 0, MAX_LEVEL).astype(int)
        lb = np.clip(level + np.round(np.maximum(-shift, 0)), 0, MAX_LEVEL).astype(int)
        ga, ha, xa, ia = self._sample(a, ua, la)
        gb, hb, xb, ib = self._sample(b, ub, lb)
        ok = ia & ib & (pb[:, 2] < zb + c.occlusion_margin + c.occlusion_slope * pb[:, 2])
        if ok.sum() < c.min_common:
            return None
        r, unrelated = (xb - xa)[ok], float(np.hypot(spread(xa[ok]), spread(xb[ok])))
        if not jacobian:
            return r, None, None, unrelated
        A, B = (pa[ok], da[ok], fa[ok]), (pb[ok], db[ok], fb[ok])
        qa, qb = self._surface_gradient(A[0], ga[ok], ha[ok]), self._surface_gradient(B[0], gb[ok], hb[ok])
        R = (va[0][:3, :3].T @ vb[0][:3, :3]).astype(np.float32)  # camera b -> camera a
        # The same surface gradient, measured in image a and in image b.
        Ja = self._chain(qa @ R, *B) - self._chain(qa, *A)
        Jb = self._chain(qb, *B) - self._chain(qb @ R.T, *A)
        good = np.isfinite(Ja).all(1) & np.isfinite(Jb).all(1)
        return r[good].astype(float), Ja[good].astype(float), Jb[good].astype(float), unrelated

    def pair_sums(self, i: int, j: int, calib: CameraCalibration, level: int) -> PairSums | None:
        e = self.residuals(i, j, calib, level)
        if e is None or len(e[0]) < self.cfg.min_common:
            return None
        r, Ja, Jb, unrelated = e
        r = r - np.median(r)
        sigma = max(self.cfg.min_sigma, spread(r))
        w = 1.0 / (1.0 + (r / (2.0 * sigma)) ** 2) ** 2 / sigma ** 2  # Geman-McClure: moving objects and highlights
        n = w.sum()
        Ja, Jb = Ja - (w @ Ja) / n, Jb - (w @ Jb) / n  # the free offset of the pair
        W = w[:, None]
        H, own = (Ja * W).T @ Jb, (Ja * W).T @ Ja + (Jb * W).T @ Jb
        noise = 0.5 * own * np.sqrt(self.cfg.points_per_sample / len(r))
        # Without the share of the noise: on a plain floor both spreads consist of nothing else, which is no mismatch.
        n2 = self.cfg.min_sigma ** 2
        mismatch = np.sqrt((sigma ** 2 - n2) / max(unrelated ** 2 - n2, n2))
        return PairSums(i, j, 0.5 * (H + H.T), 0.5 * (Ja + Jb).T @ (w * r), noise, len(r), sigma, float(mismatch))

    def prepare(self, calib: CameraCalibration, level: int) -> None:
        for i in range(len(self.keyframes)):
            self._prepare(i, calib, level)

    def sums(self, calib: CameraCalibration, level: int, only: Callable[[int, int], bool] | None = None) -> list[PairSums]:
        out = []
        for i, k in enumerate(self.keyframes):
            for j in k.partners:
                for a, b in ((i, j), (j, i)):
                    if only is None or only(a, b):
                        s = self.pair_sums(a, b, calib, level)
                        if s is not None:
                            out.append(s)
        return out
