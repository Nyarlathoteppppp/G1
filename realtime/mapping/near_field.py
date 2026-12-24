"""A depth camera for the floor in front of the feet, where the LiDAR in the head cannot look.

What matters there is a few centimetres high, so a picture is worth as much as its mounting is known: one degree lifts the floor by
2.5 cm at 1.5 m. A little further ahead both sensors see the same floor. The difference is measured with every picture, averaged
over some seconds and taken out. The camera is not used before that has happened, nor when the difference is implausible.
What the local map does with the points is described in `LocalMapConfig`.
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass

import numpy as np

from realtime.geometry import transform


@dataclass
class NearConfig:
    max_age: float = 0.25            # of a picture at the end of the scan with which it is used [s]
    min_pairs: int = 150             # points on floor that the LiDAR has seen too
    settle: int = 5                  # comparisons before the camera is used
    memory: int = 50                 # comparisons that the correction is averaged over
    max_tilt: float = math.radians(4.0)
    max_lift: float = 0.06           # [m]
    body: tuple = ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0))   # box around what the camera sees of the robot itself, body frame [m]


class NearField:
    """`offer` may be called from another thread than the rest."""

    def __init__(self, config: NearConfig | None = None):
        self.cfg = config or NearConfig()
        self._pictures: deque = deque(maxlen=4)
        self.lens = np.zeros(3)
        self.turn, self.shift = np.zeros(3), np.zeros(3)    # correction: small rotation about the lens [rad] and shift [m], IMU frame
        self.compared = 0
        self.rms = math.nan
        self._used = -math.inf       # time of the last picture that was used
        self.state = "silent"        # silent: no fresh pictures, waiting: not enough floor in common yet, aligned: in use, misaligned

    def offer(self, t: float, points: np.ndarray, lens: np.ndarray) -> None:
        """Points of one picture and the place of the lens, both in the IMU frame at time t."""
        self._pictures.append((t, points, lens))

    def outside(self, points: np.ndarray, T_body_imu: np.ndarray) -> np.ndarray:
        """Without the robot's own feet, knees and hands."""
        b = transform(T_body_imu, points)
        lo, hi = np.asarray(self.cfg.body, np.float32)
        return points[~((b > lo) & (b < hi)).all(1)]

    def correct(self, points: np.ndarray) -> np.ndarray:
        return points + (np.cross(self.turn, points - self.lens) + self.shift).astype(np.float32)

    def points(self, t: float, pose_at, T_body_imu: np.ndarray, local) -> tuple[np.ndarray, np.ndarray] | None:
        """Points and lens in the frame of `local` for the scan that ends at t, None while there is nothing new to rely on.
        pose_at: pose of the IMU at a time shortly before t."""
        c = self.cfg
        k = max((k for k in tuple(self._pictures) if k[0] <= t), key=lambda k: k[0], default=None)
        T = None if k is None or t - k[0] > c.max_age else pose_at(k[0])
        if T is None:
            self.state = "silent"
            return None
        if k[0] == self._used:       # one picture is evidence once, the map wants two for an obstacle
            return None
        self._used = k[0]
        T, self.lens = np.asarray(T), np.asarray(k[2], float)
        world = transform(T, self.correct(self.outside(k[1], T_body_imu)))
        origin = T[:3, :3] @ (self.lens + self.shift) + T[:3, 3]
        pairs, height, slope_x, slope_y, rms = local.near_offset(world, origin)
        if pairs >= c.min_pairs:
            self.compared, self.rms = self.compared + 1, rms
            gain = 0.5 if self.compared <= c.settle else 1.0 / min(self.compared - c.settle + 2, c.memory)
            self.turn += gain * T[:3, :3].T @ [-slope_y, slope_x, 0.0]
            self.shift -= gain * height * T[2, :3]
        off = np.linalg.norm(self.turn) > c.max_tilt or np.linalg.norm(self.shift) > c.max_lift
        self.state = "misaligned" if off else "aligned" if self.compared >= c.settle else "waiting"
        return (world, origin) if self.state == "aligned" else None

    @property
    def present(self) -> bool:
        return bool(self._pictures)

    def status(self) -> dict:
        return {"state": self.state, "tilt_deg": round(math.degrees(np.linalg.norm(self.turn)), 2), "lift_mm": round(float(np.linalg.norm(self.shift)) * 1e3, 1),
                "compared": self.compared, "rms_mm": None if math.isnan(self.rms) else round(self.rms * 1e3, 1)}
