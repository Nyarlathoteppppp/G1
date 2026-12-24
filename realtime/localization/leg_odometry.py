"""Velocity of the robot from its legs: the foot that carries the weight does not move.

This is far less accurate than LiDAR, but it needs no structure around the robot. The odometry uses it as
a weak measurement, so that it only matters in directions LiDAR cannot see (a corridor with blank walls).
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass

import numpy as np


@dataclass(slots=True)
class LegConfig:
    window: float = 0.05          # averaging time; removes the impact when a foot lands [s]
    switch_height: float = 0.012  # difference in foot height at which the lower foot carries the weight [m]
    sigma: float = 0.25           # one sample with a clear stance foot [m/s]; makes the drift on real G1 walks fit the expected one
    sigma_scale: float = 0.20     # slip and rolling of the foot grow with speed
    max_speed: float = 3.0
    history: float = 0.5          # samples kept, so that a scan can ask for its own time [s]


class LegOdometry:
    """Feed foot positions (and velocities, if the driver has them) relative to the IMU, in the IMU frame."""

    def __init__(self, config: LegConfig | None = None):
        self.cfg = config or LegConfig()
        self._rows: deque = deque()

    def push(self, t: float, feet: np.ndarray, feet_velocity: np.ndarray | None, gyro: np.ndarray, up: np.ndarray) -> None:
        """feet: (2, 3). gyro: body rate in the IMU frame without bias. up: unit vector against gravity, IMU frame."""
        c = self.cfg
        feet = np.asarray(feet, float).reshape(2, 3)
        if self._rows and t <= self._rows[-1][0]:
            return
        if feet_velocity is None:
            old = next((r for r in reversed(self._rows) if t - r[0] >= 0.01), None)
            if old is None:
                self._rows.append((t, feet, None, 0.0))
                return
            feet_velocity = (feet - old[1]) / (t - old[0])
        # A point fixed to the ground: 0 = v + w x r + dr/dt
        v = -(np.cross(gyro, feet) + np.asarray(feet_velocity, float).reshape(2, 3))
        h = feet @ up
        w = 1.0 / (1.0 + np.exp(np.clip((h - h[::-1]) / (0.25 * c.switch_height), -50, 50)))
        spread = float(np.linalg.norm(v[0] - v[1])) * float(np.sqrt(w[0] * w[1]))
        self._rows.append((t, feet, w @ v, spread))
        while t - self._rows[0][0] > c.history:
            self._rows.popleft()

    def velocity(self, t: float | None = None) -> tuple[float, np.ndarray, float] | None:
        """(time, velocity of the IMU in the IMU frame, standard deviation), averaged over a window around t."""
        rows = list(self._rows)      # `push` may run in another thread
        if not rows:
            return None
        t = rows[-1][0] - 0.5 * self.cfg.window if t is None else t
        rows = [r for r in rows if r[2] is not None and abs(r[0] - t) <= 0.5 * self.cfg.window]
        if len(rows) < 3:
            return None
        v = np.mean([r[2] for r in rows], 0)
        speed = float(np.linalg.norm(v))
        if speed > self.cfg.max_speed:
            return None
        sigma = float(np.hypot(self.cfg.sigma + self.cfg.sigma_scale * speed, np.mean([r[3] for r in rows])))
        return 0.5 * (rows[0][0] + rows[-1][0]), v, sigma


# Leg chain of the G1 from the official description (unitree_ros g1_29dof*.urdf, the same in all variants):
# joint origin in the parent frame, constant pitch of the joint frame, joint axis. Left leg; the right leg is
# its mirror image. Joint order as in rt/lowstate: hip pitch, hip roll, hip yaw, knee, ankle pitch, ankle roll.
_LEG = (((0.0, 0.064452, -0.1027), 0.0, 1), ((0.0, 0.052, -0.030465), -0.1749, 0), ((0.025001, 0.0, -0.12412), 0.0, 2),
        ((-0.078273, 0.0021489, -0.17734), 0.1749, 1), ((0.0, -9.4445e-05, -0.30001), 0.0, 1), ((0.0, 0.0, -0.017558), 0.0, 0))
_SOLE = np.array([0.035, 0.0, -0.035])  # middle of the sole below the ankle roll joint


def _axis_rotation(axis: int, angle: np.ndarray) -> np.ndarray:
    c, s = np.cos(angle), np.sin(angle)
    R = np.zeros(np.shape(angle) + (3, 3))
    i, j = (axis + 1) % 3, (axis + 2) % 3
    R[..., axis, axis] = 1.0
    R[..., i, i] = R[..., j, j] = c
    R[..., i, j], R[..., j, i] = -s, s
    return R


def feet_in_pelvis(q: np.ndarray) -> np.ndarray:
    """Middle of both soles in the pelvis frame. q: (..., 12) leg joint angles, left leg first. Returns (..., 2, 3)."""
    q = np.asarray(q, float)
    out = np.empty(q.shape[:-1] + (2, 3))
    for side, mirror in enumerate((1.0, -1.0)):
        p = np.broadcast_to(_SOLE, q.shape[:-1] + (3,))
        for k in range(5, -1, -1):
            origin, pitch, axis = _LEG[k]
            p = np.einsum("...ij,...j->...i", _axis_rotation(axis, q[..., 6 * side + k]), p)
            if pitch:
                p = p @ _axis_rotation(1, np.array(pitch)).T
            p = p + np.array(origin) * (1.0, mirror, 1.0)
        out[..., side, :] = p
    return out


def torso_in_pelvis(yaw: float, roll: float = 0.0, pitch: float = 0.0, lift: float = 0.044) -> np.ndarray:
    """T_pelvis_torso for the waist angles; roll and pitch are zero on robots with a locked waist."""
    T = np.eye(4)
    Rz = _axis_rotation(2, np.array(float(yaw)))
    T[:3, :3] = Rz @ _axis_rotation(0, np.array(float(roll))) @ _axis_rotation(1, np.array(float(pitch)))
    T[:3, 3] = Rz @ np.array([-0.0039635, 0.0, lift])
    return T
