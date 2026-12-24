"""Rigid transforms used on the Python side. T_a_b maps points from frame b to frame a; quaternions are xyzw."""
from __future__ import annotations

import numpy as np


def inv(T: np.ndarray) -> np.ndarray:
    R, t = T[:3, :3], T[:3, 3]
    out = np.eye(4)
    out[:3, :3], out[:3, 3] = R.T, -R.T @ t
    return out


def transform(T: np.ndarray, p: np.ndarray) -> np.ndarray:
    return p @ T[:3, :3].T.astype(p.dtype) + T[:3, 3].astype(p.dtype)


def make(R: np.ndarray | None = None, t=None) -> np.ndarray:
    T = np.eye(4)
    if R is not None:
        T[:3, :3] = R
    if t is not None:
        T[:3, 3] = t
    return T


def rot(axis: str, angle: float) -> np.ndarray:
    c, s = np.cos(angle), np.sin(angle)
    i = "xyz".index(axis)
    R = np.eye(3)
    a, b = (i + 1) % 3, (i + 2) % 3
    R[a, a] = R[b, b] = c
    R[a, b], R[b, a] = -s, s
    return R


def yaw_of(R: np.ndarray) -> float:
    return float(np.arctan2(R[1, 0], R[0, 0]))


def levelled(T_world_imu: np.ndarray, T_imu_body: np.ndarray, ground_offset: float) -> np.ndarray:
    """Heading and position of the body without its roll and pitch, on the ground. `ground_offset`: height of the ground relative to the IMU."""
    T = T_world_imu @ T_imu_body
    return make(rot("z", yaw_of(T)), [T[0, 3], T[1, 3], T_world_imu[2, 3] + ground_offset])


def quat_to_matrix(q) -> np.ndarray:
    x, y, z, w = np.asarray(q, float) / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def matrix_to_quat(R: np.ndarray) -> np.ndarray:
    from scipy.spatial.transform import Rotation

    q = Rotation.from_matrix(R).as_quat()
    return q if q[3] >= 0 else -q


def wrap(a):
    return (np.asarray(a) + np.pi) % (2 * np.pi) - np.pi


def rotation_angle(R: np.ndarray) -> float:
    return float(np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1)))
