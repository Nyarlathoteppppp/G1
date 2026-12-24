"""Delay compensation for slow predictors.

A model that needs 0.7 s sees the world as it was 0.7 s ago. Its output is only meaningful together with
the pose at which its newest image was exposed, so predictions are stamped with that pose, moved to the
odometry frame once and never expressed in "the current body frame" again. Whether they are still useful
is decided when they are consumed: age, remaining length, deviation and collisions against the live map.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from realtime.geometry import transform


@dataclass
class StampedPath:
    """Path predicted from an observation. `points_body` has x forward, y left in the body frame at `t_obs`."""
    t_obs: float
    points_body: np.ndarray
    T_odom_body: np.ndarray          # body pose at t_obs
    source: str = "model"
    goal_id: int = 0
    confidence: float = 1.0
    points_odom: np.ndarray = field(init=False)

    def __post_init__(self):
        p = np.asarray(self.points_body, float)
        if p.shape[1] == 2:
            p = np.column_stack([p, np.zeros(len(p))])
        self.points_odom = transform(self.T_odom_body, p)


@dataclass
class ReanchorConfig:
    max_age: float = 1.6             # older predictions are dropped [s]
    time_constant: float = 0.9       # trust decays with exp(-age / time_constant)
    max_offset: float = 0.45         # robot must still be this close to the path [m]
    min_remaining: float = 0.35      # path left in front of the robot [m]
    clearance: float = 0.28          # required distance of the remaining path to obstacles [m]
    escape_length: float = 0.5       # on this first part it only has to stay as clear as the robot is now [m]


@dataclass
class Reanchored:
    path: np.ndarray | None          # remaining path in the odometry frame, starts at the robot
    weight: float
    reason: str


def reanchor(pred: StampedPath | None, now: float, position: np.ndarray, goal_id: int, clearance_at,
             cfg: ReanchorConfig = ReanchorConfig()) -> Reanchored:
    """Checks a prediction against the present. `clearance_at(points)` returns obstacle distances in metres."""
    if pred is None:
        return Reanchored(None, 0.0, "none")
    age, sizes = now - pred.t_obs, np.abs(np.r_[np.ravel(pred.points_odom), np.ravel(pred.T_odom_body), np.ravel(position), pred.confidence])
    if not (age > -0.1 and len(pred.points_odom) and (sizes < 1e6).all()):       # False for nan, too
        return Reanchored(None, 0.0, "invalid")      # a model may return anything, and an image from the future has a wrong stamp
    if age > cfg.max_age:
        return Reanchored(None, 0.0, "expired")
    if pred.goal_id != goal_id:
        return Reanchored(None, 0.0, "other_goal")
    p = np.vstack([pred.T_odom_body[:2, 3], pred.points_odom[:, :2]])
    q = np.asarray(position, float)[:2]
    a, d = p[:-1], np.diff(p, axis=0)
    l2 = np.maximum((d ** 2).sum(1), 1e-9)
    u = np.clip(((q - a) * d).sum(1) / l2, 0, 1)
    foot = a + u[:, None] * d
    dist = np.linalg.norm(foot - q, axis=1)
    k = int(np.argmin(dist))
    if dist[k] > cfg.max_offset:
        return Reanchored(None, 0.0, "off_path")
    rest = np.vstack([q, p[k + 1:]]) if u[k] < 0.999 else np.vstack([q, p[k + 2:]])
    if len(rest) < 2 or np.linalg.norm(np.diff(rest, axis=0), axis=1).sum() < cfg.min_remaining:
        return Reanchored(None, 0.0, "consumed")
    seg = np.concatenate([np.linspace(rest[i], rest[i + 1], 6)[1:] for i in range(len(rest) - 1)])
    clear = np.asarray(clearance_at(seg))
    # A robot that already stands in a tight place may follow a path out of it, as long as it does not get tighter.
    here = float(np.asarray(clearance_at(q[None]))[0])
    near = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(np.vstack([q, seg]), axis=0), axis=1))][1:] < cfg.escape_length
    tight = clear < np.where(near, np.clip(here - 0.02, 0.03, cfg.clearance), cfg.clearance)       # 0: inside of something
    if tight.any():
        n = int(np.argmax(tight))
        if n < 6:  # blocked right away
            return Reanchored(None, 0.0, "blocked")
        rest = np.vstack([q, seg[: n - 2]])
        if np.linalg.norm(rest[-1] - q) < cfg.min_remaining:
            return Reanchored(None, 0.0, "blocked")
    w = pred.confidence * float(np.exp(-max(0.0, age) / cfg.time_constant)) * (1 - dist[k] / cfg.max_offset * 0.5)
    return Reanchored(rest, float(np.clip(w, 0, 1)), "ok")
