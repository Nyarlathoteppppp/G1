"""Sensor data along a prescribed walking trajectory, without physics: fast input for odometry tests.

The gait is a smooth imitation (bob, sway, yaw oscillation), not a recording. Use closed_loop.py for a robot
that really walks.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation

from realtime.config import g1
from realtime.sensors.types import LidarScan

from .sensors import ImuModel, Mid360
from .world import World

GRAVITY = 9.80665


@dataclass
class SyntheticRun:
    imu: np.ndarray          # (N, 7) time, gyro, specific force
    scans: list              # LidarScan
    truth: list              # T_world_imu at the end of every scan
    velocity: np.ndarray     # (N, 4) time and true velocity of the IMU in the IMU frame
    scene: object = None     # with `track`, the true poses of the IMU: for further sensors on the same walk
    track: object = None


class _Track:
    def __init__(self, t0: float, dt: float, R: np.ndarray, p: np.ndarray):
        self.t0, self.dt, self.R, self.p = t0, dt, R, p

    def at(self, t: np.ndarray):
        i = np.clip((np.asarray(t) - self.t0) / self.dt, 0, len(self.p) - 2)
        k = i.astype(int)
        b = (i - k)[:, None]
        return self.R[k], self.p[k] * (1 - b) + self.p[k + 1] * b


def walk(world: World, seconds: float, speed: float = 0.8, start=(0.0, 0.0), stand: float = 3.0, step_rate: float = 1.8, seed: int = 0,
         points: int = 20000, turn_rate: float = 0.0, bias: float = 0.04) -> SyntheticRun:
    """Stands for `stand` seconds, then walks along x (or on a circle with `turn_rate`)."""
    rng = np.random.default_rng(seed)
    dt = 1e-3
    t = np.arange(-1, int(seconds / dt)) * dt
    u = np.maximum(0, t - stand)
    s = speed * (u - 1 + np.exp(-u))
    a = np.minimum(1, u) ** 2 * (3 - 2 * np.minimum(1, u))
    heading = turn_rate / max(speed, 1e-6) * s
    if turn_rate:
        r = speed / turn_rate
        x, y = r * np.sin(heading), r * (1 - np.cos(heading))
    else:
        x, y = s, np.zeros_like(s)
    w = np.pi * step_rate * t
    side = 0.02 * a * np.sin(w)
    p = np.column_stack([start[0] + x - side * np.sin(heading), start[1] + y + side * np.cos(heading), 0.75 + 0.015 * a * np.sin(2 * w)])
    R = Rotation.from_euler("zyx", np.column_stack([heading + 0.05 * a * np.sin(w), 0.02 * a * np.sin(2 * w + 1), 0.02 * a * np.sin(w + 0.5)]))
    X = np.asarray(g1.T_BODY_IMU)
    Ri = (R * Rotation.from_matrix(X[:3, :3])).as_matrix()
    pi = p + R.apply(X[:3, 3])
    acc = (pi[2:] - 2 * pi[1:-1] + pi[:-2]) / dt ** 2
    rate = (Rotation.from_matrix(Ri[:-1]).inv() * Rotation.from_matrix(Ri[1:])).as_rotvec() / dt
    force = np.einsum("nji,nj->ni", Ri[1:-1], acc + [0, 0, GRAVITY])
    raw = np.column_stack([rate[1:], force])
    imu = ImuModel(rng)
    imu.accel_bias = rng.normal(0, bias, 3)
    n = len(raw) // 5
    rows = np.array([np.r_[t[1 + 5 * k] + 2 * dt, imu.measure(raw[5 * k:5 * k + 5].mean(0))] for k in range(n)])
    vel = np.einsum("nji,nj->ni", Ri[1:-1], (pi[2:] - pi[:-2]) / (2 * dt))[::5]
    scene, people = world.scene()
    place = [w.position() for w in world.walkers]
    track, lidar = _Track(t[0], dt, Ri, pi), Mid360(rng, points=points)
    scans, truth = [], []
    for te in np.arange(0.9, seconds - 0.05, lidar.period):
        m = int(round((te - 0.5 * lidar.period - t[0]) / dt))
        for i, w, q in zip(people, world.walkers, place):             # people of the scene keep pace with the robot
            scene.move(i, (q[0] + x[m], q[1] + y[m], w.height / 2), np.eye(3, dtype=np.float32))
        scan: LidarScan = lidar.scan(scene, track, te)
        k = int(round((te - t[0]) / dt))
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = Ri[k], pi[k]
        scans.append(scan), truth.append(T)
    return SyntheticRun(rows, scans, truth, np.column_stack([t[1:-1][::5], vel]), scene, track)
