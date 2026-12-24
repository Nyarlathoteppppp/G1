"""MID-360, IMU and camera models for the simulator. Noise levels follow the public datasheets."""
from __future__ import annotations

from collections import deque

import numpy as np

from realtime import _core
from realtime.calibration.state import CameraCalibration
from realtime.config import g1
from realtime.geometry import make, matrix_to_quat, rot
from realtime.sensors.types import CameraModel, LidarScan


class PoseHistory:
    """True IMU poses at the physics rate, interpolated for single laser shots and image rows."""

    def __init__(self, seconds: float = 0.6, dt: float = 0.0025):
        self._t: deque = deque(maxlen=int(seconds / dt))
        self._p: deque = deque(maxlen=int(seconds / dt))
        self._q: deque = deque(maxlen=int(seconds / dt))

    def add(self, t: float, R: np.ndarray, p: np.ndarray) -> None:
        q = matrix_to_quat(R)
        if self._q and np.dot(q, self._q[-1]) < 0:
            q = -q
        self._t.append(t), self._p.append(p), self._q.append(q)

    def at(self, t: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        ts, ps, qs = np.array(self._t), np.array(self._p), np.array(self._q)
        k = np.clip(np.searchsorted(ts, t, "right") - 1, 0, len(ts) - 2)
        a = np.clip((t - ts[k]) / (ts[k + 1] - ts[k]), 0, 1)[:, None]
        p = ps[k] * (1 - a) + ps[k + 1] * a
        q = qs[k] * (1 - a) + qs[k + 1] * a
        q /= np.linalg.norm(q, axis=1, keepdims=True)
        x, y, z, w = q.T
        R = np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w), 2 * (x * y + z * w), 1 - 2 * (x * x + z * z),
                      2 * (y * z - x * w), 2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)], 1).reshape(-1, 3, 3)
        return R, p


class Mid360:
    """10 Hz, 200 000 points/s, 360 x 59 degrees, non-repetitive.

    The exact scan pattern is not published as a formula; two incommensurate oscillations give a similar
    density and the property that matters, namely that consecutive scans hit different spots.
    """

    def __init__(self, rng: np.random.Generator, rate: float = 10.0, points: int = 20000, range_sigma: float = 0.02,
                 angle_sigma: float = np.radians(0.10), dropout: float = 0.02, max_range: float = 40.0):
        self.rng, self.period, self.points = rng, 1.0 / rate, points
        self.range_sigma, self.angle_sigma, self.dropout, self.max_range = range_sigma, angle_sigma, dropout, max_range

    def directions(self, t: np.ndarray) -> np.ndarray:
        k = np.arange(len(t)) % 4
        az = 2 * np.pi * 21.317 * t + k * np.pi / 2
        s = np.sin(2 * np.pi * 173.21 * t + k * 0.9) * 0.5 + 0.5
        el = np.radians(-7 + 59 * (0.5 - 0.5 * np.cos(np.pi * s)) * 0.5 + 59 * 0.5 * s)
        c = np.cos(el)
        return np.column_stack([c * np.cos(az), c * np.sin(az), np.sin(el)])

    def scan(self, scene, history: PoseHistory, t_end: float, self_cast=None) -> LidarScan:
        t0 = t_end - self.period
        rel = (np.arange(self.points) + 0.5) * self.period / self.points
        d = self.directions(t0 + rel)
        R_wi, p_wi = history.at(t0 + rel)
        X = g1.T_IMU_LIDAR
        origins = np.einsum("nij,j->ni", R_wi, X[:3, 3]) + p_wi
        noisy = d + self.rng.normal(0, self.angle_sigma, d.shape)
        noisy /= np.linalg.norm(noisy, axis=1, keepdims=True)
        dirs = np.einsum("nij,nj->ni", R_wi, noisy @ X[:3, :3].T)
        r, prim, normal = scene.cast(origins.astype(np.float32), dirs.astype(np.float32), self.max_range)
        if self_cast is not None:
            r = np.minimum(r, self_cast(origins, dirs))
        r = r + self.rng.normal(0, self.range_sigma, len(r))
        ok = np.isfinite(r) & (r > 0.1) & (self.rng.random(len(r)) > self.dropout)
        return LidarScan(t0, t_end, (d[ok] * r[ok, None]).astype(np.float32), rel[ok].astype(np.float32))


class ImuModel:
    """BMI088-class noise, slowly varying bias, saturation at +-4 g as configured in the MID-360."""

    def __init__(self, rng: np.random.Generator, rate: float = 200.0):
        self.rng = rng
        self.gyro_bias = rng.normal(0, np.radians(0.3), 3)
        self.accel_bias = rng.normal(0, 0.04, 3)
        self._gn, self._an = np.radians(0.014) * np.sqrt(rate), 175e-6 * 9.81 * np.sqrt(rate)

    def measure(self, true: np.ndarray) -> np.ndarray:
        """true: gyro and specific force averaged over the sampling interval."""
        w = true[:3] + self.gyro_bias + self.rng.normal(0, self._gn, 3)
        a = true[3:] + self.accel_bias + self.rng.normal(0, self._an, 3)
        return np.concatenate([w, np.clip(a, -39.2, 39.2)])


class SimCamera:
    """`model` is what the software believes, `truth` where the lens is and how its clock runs."""

    def __init__(self, model: CameraModel, rng: np.random.Generator, noise: float = 2.0):
        self.model, self.truth, self.rng, self.noise = model, model, rng, noise
        K = model.K
        v, u = np.mgrid[0:model.height, 0:model.width]
        r = np.stack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones_like(u, float)], -1).reshape(-1, 3)
        self._rays = (r / np.linalg.norm(r, axis=1, keepdims=True)).astype(np.float32)

    def move(self, d: np.ndarray) -> None:
        """The mounting and the clock change by d (see calibration/state.py). Nobody tells the software."""
        self.truth = CameraCalibration.of(self.truth).plus(d).apply(self.truth)

    def stamp(self, t: float) -> float:
        """What the camera writes on an image that was exposed at t."""
        return t - self.truth.time_offset

    def capture(self, scene, history: PoseHistory, t: float) -> tuple[np.ndarray, np.ndarray]:
        """Image exposed at t (middle row) and its true depth. Rows are exposed one after the other."""
        c = self.truth
        rows = t + (np.arange(c.height) / (c.height - 1) - 0.5) * c.readout_time
        R, p = history.at(rows)
        X = c.T_imu_cam
        T = np.zeros((c.height, 3, 4), np.float32)
        T[:, :, :3] = R @ X[:3, :3]
        T[:, :, 3] = np.einsum("nij,j->ni", R, X[:3, 3]) + p
        image, depth = scene.render(self._rays, T, c.width, c.height, 0.85, 40.0)
        if self.noise:
            image = np.clip(image.astype(np.float32) + self.rng.normal(0, self.noise, image.shape).astype(np.float32), 0, 255).astype(np.uint8)
        return image, depth


def mounted_off(T_imu_cam: np.ndarray, rng: np.random.Generator, degrees: float = 1.0, metres: float = 0.01) -> np.ndarray:
    """Where a lens really is whose roll, pitch and height differ from the drawing by errors with these standard deviations."""
    roll, pitch, lift = rng.normal(0, [np.radians(degrees), np.radians(degrees), metres])
    B = np.asarray(g1.T_BODY_IMU)[:3, :3]
    out = make(B.T @ rot("x", roll) @ rot("y", pitch) @ B @ T_imu_cam[:3, :3])
    out[:3, 3] = T_imu_cam[:3, 3] + B.T @ [0, 0, lift]
    return out


class SimDepth:
    """Stereo depth picture of the floor in front of the feet. A ray for every fourth column and row; what follows is the code for
    real pictures. The noise is what remained of two D435i on real floors after a plane per picture had been taken out
    (0.2 cm at 0.8 m, 0.6 cm at 1.75 m); from picture to picture that plane moved by 0.1 degrees and 2 mm."""

    STEP = 4

    def __init__(self, model: CameraModel, rng: np.random.Generator, mounted: np.ndarray | None = None, max_range: float = 2.0):
        """`mounted` is the true pose of the lens in the IMU frame, if it is not the one that the software believes."""
        self.model, self.rng, self.max_range = model, rng, max_range
        self.mounted = model.T_imu_cam if mounted is None else mounted
        s = self.STEP
        shift = np.array([[1 / s, 0, 0.5 / s - 0.5], [0, 1 / s, 0.5 / s - 0.5], [0, 0, 1]])
        self._K = shift @ model.K
        self._shape = (model.height // s, model.width // s)
        v, u = np.mgrid[0:self._shape[0], 0:self._shape[1]]
        r = np.stack([(u - self._K[0, 2]) / self._K[0, 0], (v - self._K[1, 2]) / self._K[1, 1], np.ones(u.shape)], -1).reshape(-1, 3)
        self._cos = 1 / np.linalg.norm(r, axis=1)
        self._rays = r * self._cos[:, None]

    def capture(self, scene, history: PoseHistory, t: float, self_cast=None) -> tuple[np.ndarray, np.ndarray]:
        """Points and the place of the lens in the IMU frame at time t."""
        R, p = history.at(np.array([t]))
        X = self.mounted
        origin = np.tile(R[0] @ X[:3, 3] + p[0], (len(self._rays), 1))
        dirs = self._rays @ (R[0] @ X[:3, :3]).T
        r = scene.cast(origin.astype(np.float32), dirs.astype(np.float32), 1.5 * self.max_range)[0]
        if self_cast is not None:
            r = np.minimum(r, self_cast(origin, dirs))
        z = np.where(np.isfinite(r), r * self._cos, 0.0)
        tilt = self.rng.normal(0, np.radians(0.1), 2)
        z *= 1 + self._rays[:, :2] / self._cos[:, None] @ tilt
        z += (z > 0) * (self.rng.normal(0, 0.002) + self.rng.normal(0, 1, len(z)) * (0.001 + 0.0013 * z ** 2))
        image = np.round(np.clip(z, 0, 60) * 1000).astype(np.uint16).reshape(self._shape)
        points = _core.depth_points(image, self._K, 0.001, 2, max_range=self.max_range)
        X = self.model.T_imu_cam
        return (points @ X[:3, :3].T + X[:3, 3]).astype(np.float32), X[:3, 3].copy()
