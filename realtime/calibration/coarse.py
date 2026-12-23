"""Coarse camera-IMU calibration without a target and without an initial guess of the mounting.

Steps, with what each one needs in order to be observable:
  1. visual_rotations: rotation between consecutive images, from tracked features and the essential matrix.
     Needs intrinsics, texture, and image pairs that are close in time.
  2. time_offset: correlation of the *magnitudes* of the visual and the gyro rotation rate. Independent of the
     mounting. Needs a rotation rate that varies; at a constant rate the correlation is flat. The true offset has
     to lie inside the search range: with a periodic gait a value outside is answered with one that is a stride off.
  3. hand_eye_rotation: R_imu_cam from w_imu = R_imu_cam w_cam. Needs rotation about two axes that are not
     parallel. With rotation about one axis only, the angle about that axis remains unknown, and
     `axis_ratio` says so. A walking robot turns mostly about the vertical; bow or sway the torso on purpose.
The translation is not estimated: monocular rotation-only data do not contain it, and drawing dimensions
are within the convergence region of the photometric refinement (pairs.py, online.py).
"""
from __future__ import annotations

from collections.abc import Callable, Iterable
from dataclasses import dataclass

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from realtime.sensors.types import CameraModel


@dataclass
class VisualRotations:
    """Mean angular rate of the camera over [t0, t1], camera frame."""

    t0: np.ndarray
    t1: np.ndarray
    rate: np.ndarray      # (N, 3) [rad/s]
    inliers: np.ndarray


@dataclass
class CoarseResult:
    R_imu_cam: np.ndarray
    time_offset: float        # added to image stamps
    residual: float           # RMS of the rate residual [rad/s]
    axis_ratio: float         # second / first singular value of the rate covariance, 0 = one axis only
    sigma_rotation: float     # standard deviation about the weakest axis [rad]
    sigma_time: float         # [s]
    correlation: float        # correlation of the rate magnitudes over the inliers
    lead: float               # correlation of the best time offset minus that of the next peak
    inliers: int
    samples: int
    ok: bool
    reasons: list


def undistort(cam: CameraModel, uv: np.ndarray) -> np.ndarray:
    """Pixels to normalised image coordinates."""
    p, K, D = uv.reshape(-1, 1, 2).astype(np.float64), np.asarray(cam.K, float), np.ravel(cam.D).astype(float)
    if cam.model == "equidistant":
        return cv2.fisheye.undistortPoints(p, K, D[:4]).reshape(-1, 2)
    return cv2.undistortPoints(p, K, D if cam.model == "radtan" else None).reshape(-1, 2)


def relative_rotation(a: np.ndarray, b: np.ndarray, threshold: float) -> tuple[np.ndarray, int] | None:
    """R with x_b ~ R x_a, from normalised coordinates of tracked points. Falls back to a pure rotation when
    the translation is too small for an essential matrix; that is the case the matrix cannot represent."""
    pa, pb = np.column_stack([a, np.ones(len(a))]), np.column_stack([b, np.ones(len(b))])
    pa, pb = pa / np.linalg.norm(pa, axis=1)[:, None], pb / np.linalg.norm(pb, axis=1)[:, None]
    keep = np.ones(len(a), bool)
    for _ in range(4):  # Kabsch on bearings with trimming
        u, _, vt = np.linalg.svd(pb[keep].T @ pa[keep])
        R = u @ np.diag([1, 1, np.linalg.det(u @ vt)]) @ vt
        e = np.linalg.norm(pb - pa @ R.T, axis=1)
        keep = e < max(threshold, 2.5 * np.median(e))
    pure = int((e < threshold).sum())
    E, mask = cv2.findEssentialMat(a, b, np.eye(3), method=cv2.USAC_MAGSAC, prob=0.999, threshold=threshold)
    if E is None or E.shape != (3, 3):
        return (R, pure) if pure >= 30 else None
    n = int(mask.sum())
    if pure > 0.8 * mask.size or n < 30:
        return (R, pure) if pure >= 30 else None
    # The two decompositions differ by half a turn about the baseline. The bearings alone tell them apart,
    # also when parallax is too small for a depth test.
    angle, Re = min(((Rotation.from_matrix(x @ R.T).magnitude(), x) for x in cv2.decomposeEssentialMat(E)[:2]), key=lambda x: x[0])
    return (Re, n) if angle < np.radians(20) else None


def visual_rotations(cam: CameraModel, stamps: np.ndarray, image: Callable[[int], np.ndarray], indices: Iterable[int],
                     max_gap: float = 0.25, features: int = 600, threshold_px: float = 0.7) -> VisualRotations:
    out, prev = [], None
    thr = threshold_px / float(cam.K[0, 0])
    lk = dict(winSize=(21, 21), maxLevel=4)
    for i in indices:
        im = image(i)
        g = im if im.ndim == 2 else cv2.cvtColor(im, cv2.COLOR_BGR2GRAY)
        if prev is not None and 0 < stamps[i] - stamps[prev[0]] < max_gap:
            q = cv2.goodFeaturesToTrack(prev[1], features, 0.005, 12)
            if q is not None and len(q) >= 50:
                r, ok, _ = cv2.calcOpticalFlowPyrLK(prev[1], g, q, None, **lk)
                back, ok2, _ = cv2.calcOpticalFlowPyrLK(g, prev[1], r, None, **lk)
                m = (ok.ravel() == 1) & (ok2.ravel() == 1) & (np.linalg.norm((back - q).reshape(-1, 2), axis=1) < 0.5)
                e = relative_rotation(undistort(cam, q[m]), undistort(cam, r[m]), thr) if m.sum() >= 50 else None
                if e is not None:
                    dt = stamps[i] - stamps[prev[0]]
                    # x_b = R x_a is the inverse of the camera's own rotation.
                    out.append((stamps[prev[0]], stamps[i], *(-Rotation.from_matrix(e[0]).as_rotvec() / dt), e[1]))
        prev = (i, g)
    a = np.array(out).reshape(-1, 6)
    return VisualRotations(a[:, 0], a[:, 1], a[:, 2:5], a[:, 5])


class GyroIntegral:
    """Mean angular rate over an interval, first order: valid for the short intervals between images."""

    def __init__(self, t: np.ndarray, w: np.ndarray):
        self.t = t
        self.c = np.vstack([np.zeros(3), np.cumsum(0.5 * (w[1:] + w[:-1]) * np.diff(t)[:, None], axis=0)])

    def mean(self, a: np.ndarray, b: np.ndarray) -> np.ndarray:
        f = [np.interp(b, self.t, self.c[:, k]) - np.interp(a, self.t, self.c[:, k]) for k in range(3)]
        return np.column_stack(f) / (b - a)[:, None]


def time_offset(v: VisualRotations, gyro: GyroIntegral, limit: float = 1.0, step: float = 0.002) -> tuple[float, float, float]:
    """Offset that maximises the correlation of the rate magnitudes, the correlation, and its lead over the next peak.

    Walking is periodic: one stride too early or too late also correlates (0.92 instead of 0.98 for a recorded G1). The
    lead is meaningless when the true offset lies outside +-limit."""
    x = np.linalg.norm(v.rate, axis=1)
    x = np.minimum(x, np.percentile(x, 98))
    grid = np.arange(-limit, limit + step / 2, step)
    c = np.full(len(grid), -1.0)
    for i, d in enumerate(grid):
        m = (v.t0 + d >= gyro.t[0]) & (v.t1 + d <= gyro.t[-1])  # outside, the integral would stand still
        if m.sum() >= max(3, 0.7 * len(x)):
            y = np.linalg.norm(gyro.mean(v.t0[m] + d, v.t1[m] + d), axis=1)
            if x[m].std() > 1e-9 and y.std() > 1e-9:
                c[i] = np.corrcoef(x[m], y)[0, 1]
    k = int(np.argmax(c))
    d, near = grid[k], round(0.05 / step)
    if 0 < k < len(grid) - 1:
        a, b, e = c[k - 1], c[k], c[k + 1]
        d += 0.5 * step * (a - e) / min(a - 2 * b + e, -1e-12)
    padded = np.pad(c, near, constant_values=-1.0)
    top = c >= np.lib.stride_tricks.sliding_window_view(padded, 2 * near + 1).max(1)
    top[max(0, k - near):k + near + 1] = False
    second = c[top].max() if top.any() else -1.0
    return float(d), float(c[k]), float(c[k] - second)


def _procrustes(cam_rate: np.ndarray, imu_rate: np.ndarray, w: np.ndarray) -> np.ndarray:
    u, _, vt = np.linalg.svd((imu_rate * w[:, None]).T @ cam_rate)
    return u @ np.diag([1, 1, np.linalg.det(u @ vt)]) @ vt


def coarse_calibration(v: VisualRotations, gyro: GyroIntegral, gyro_bias: np.ndarray | None = None, limit: float = 1.0,
                       min_axis_ratio: float = 0.05, min_samples: int = 50, min_lead: float = 0.03) -> CoarseResult:
    """Rotation and time offset. The estimate alternates between a robust rotation fit and a small time step."""
    if len(v.t0) < min_samples:
        raise ValueError(f"only {len(v.t0)} image pairs with a usable rotation, {min_samples} are needed")
    bias = np.zeros(3) if gyro_bias is None else np.asarray(gyro_bias, float)
    dt, corr, lead = time_offset(v, gyro, limit)
    first = dt
    w = np.ones(len(v.t0))
    for _ in range(15):
        g = gyro.mean(v.t0 + dt, v.t1 + dt) - bias
        R = _procrustes(v.rate, g, w)
        e = g - v.rate @ R.T
        n = np.linalg.norm(e, axis=1)
        s = max(1e-4, 1.4826 * float(np.median(n)) / 1.54)  # median of a 3-D normal distribution's length
        w = 1.0 / (1.0 + (n / (3.0 * s)) ** 2) ** 2
        acc = (gyro.mean(v.t0 + dt + 0.005, v.t1 + dt + 0.005) - gyro.mean(v.t0 + dt - 0.005, v.t1 + dt - 0.005)) / 0.01
        step = -float((w[:, None] * acc * e).sum() / max(1e-9, (w[:, None] * acc * acc).sum()))
        dt += float(np.clip(step, -0.02, 0.02))
        if abs(step) < 1e-5:
            break
    c = v.rate * np.sqrt(w)[:, None]
    sv = np.linalg.svd(c, compute_uv=False)
    # Rotation about axis u is constrained by the rate components perpendicular to u. Errors of consecutive
    # pairs are anti-correlated (shared image) and attitude noise is not white, hence the factor 2.
    info = np.eye(3) * (c ** 2).sum() - c.T @ c
    m = n < 3 * s
    inl = int(m.sum())
    if inl > 10:  # failed image rotations dominate the raw value
        corr = float(np.corrcoef(np.linalg.norm(v.rate[m], axis=1), np.linalg.norm(g[m], axis=1))[0, 1])
    reasons = []
    ratio = float(sv[1] / sv[0])
    if ratio < min_axis_ratio:
        reasons.append("rotation about a single axis: the angle about that axis is not observable")
    if abs(first) > limit - 0.02 or abs(dt) > limit:
        reasons.append("the best time offset lies at the edge of the search range")
    if lead < min_lead:
        reasons.append("another time offset fits almost as well: the motion is periodic, vary the walking speed")
    if corr < 0.8:
        reasons.append("rate correlation is low: too little change of the rotation rate, or bad tracking")
    if inl < 0.6 * len(n):
        reasons.append("many image rotations disagree with the gyro")
    return CoarseResult(R, dt, float(np.sqrt((w * n ** 2).sum() / w.sum())), ratio,
                        float(2 * s / np.sqrt(max(1e-12, np.linalg.eigvalsh(info)[0]))),
                        float(2 * s / np.sqrt(max(1e-12, (w[:, None] * acc * acc).sum()))), corr, lead, inl, len(n), not reasons, reasons)
