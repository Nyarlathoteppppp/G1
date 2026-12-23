"""Bridges the Python camera description to the C++ core."""
from __future__ import annotations

import numpy as np

from realtime import _core

from .types import CameraModel


def core_camera(cam: CameraModel) -> _core.Camera:
    return _core.Camera(cam.model, cam.width, cam.height, np.asarray(cam.K, float), [float(v) for v in np.ravel(cam.D)[:5]])


def scaled(cam: CameraModel, factor: float) -> CameraModel:
    """Same camera after resizing the image by `factor` (pixel centres at integer coordinates)."""
    K = np.array(cam.K, float)
    K[0, 0] *= factor
    K[1, 1] *= factor
    K[0, 2] = (K[0, 2] + 0.5) * factor - 0.5
    K[1, 2] = (K[1, 2] + 0.5) * factor - 0.5
    return CameraModel(cam.name, int(round(cam.width * factor)), int(round(cam.height * factor)), K, cam.D, cam.model,
                       cam.T_imu_cam, cam.time_offset, cam.readout_time, cam.exposure_reference)


def camera_motion(lio: _core.Lio, cam: CameraModel, t: float):
    """Pose, angular rate and velocity of the camera at time t, or None when the pose is not available.

    Returns (T_world_cam, omega_cam, velocity_cam, age); `age` > 0 means the pose is an IMU prediction.
    """
    s = lio.state_at(t)
    if s is None:
        return None
    T_wi, v_w, w_i, age = s
    X = cam.T_imu_cam
    T_wc = T_wi @ X
    w_c = X[:3, :3].T @ w_i
    v_c = T_wc[:3, :3].T @ (v_w + T_wi[:3, :3] @ np.cross(w_i, X[:3, 3]))
    return T_wc, w_c, v_c, age
