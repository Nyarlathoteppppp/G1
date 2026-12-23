"""Builds the spatial memory while the robot walks.

Geometry is taken from RealtimeCore at the exposure time; the features come later from a slow encoder. An
observation therefore keeps its points in the odometry frame with the keyframe that owns them and is placed
in the map when the features arrive. Loop closures in between need no special treatment.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from realtime.geometry import inv, rotation_angle, transform
from realtime.sensors.camera_utils import camera_motion
from realtime.sensors.types import CameraModel

from .depth import PatchDepthConfig, PointWindow, View, ViewConfig, patch_depth, render_view
from .memory import MemoryConfig, SpatialMemory, UpdateStats


@dataclass
class MapperConfig:
    distance: float = 0.5            # travel between two observations [m]
    angle: float = 0.35              # or rotation [rad]
    max_yaw_rate: float = 1.0        # skip images that are blurred by fast turns [rad/s]
    before: float = 2.0              # LiDAR points used from before the exposure [s]
    after: float = 0.3               # and from after it; observations are this much behind [s]
    min_coverage: float = 0.1
    max_waiting: int = 8             # observations without features; the oldest is dropped when the encoder is too slow
    view: ViewConfig = field(default_factory=ViewConfig)
    depth: PatchDepthConfig = field(default_factory=PatchDepthConfig)
    memory: MemoryConfig = field(default_factory=MemoryConfig)


@dataclass
class Observation:
    t: float
    view: View
    keyframe: int
    points_odom: np.ndarray          # (K, 3)
    depths: np.ndarray               # (K,)
    patches: np.ndarray              # (K, 2) row, column


class SemanticMapper:
    """Call `on_scan` after RealtimeCore.on_scan, encode what `take` returns, hand the features to `insert`."""

    def __init__(self, core, cam: CameraModel, config: MapperConfig | None = None, memory: SpatialMemory | None = None):
        self.core, self.cam, self.cfg = core, cam, config or MapperConfig()
        self.memory = SpatialMemory(self.cfg.memory) if memory is None else memory     # an empty memory is falsy
        self.window = PointWindow(self.cfg.before + self.cfg.after + 0.2)
        self._image: tuple[np.ndarray, float] | None = None
        self._last: np.ndarray | None = None
        self._ready: list[Observation] = []
        self.dropped = 0

    def offer_image(self, image: np.ndarray, t: float) -> bool:
        """Keeps the image when the view has changed enough. Needs the pose at `t`, so call it after the covering scan."""
        if self._image is not None:
            return False
        m = camera_motion(self.core.lio, self.cam, t)
        if m is None or m[3] > 0.05 or np.linalg.norm(m[1]) > self.cfg.max_yaw_rate:
            return False
        if self._last is not None:
            d = inv(self._last) @ m[0]
            if np.linalg.norm(d[:3, 3]) < self.cfg.distance and rotation_angle(d[:3, :3]) < self.cfg.angle:
                return False
        self._last = m[0]
        self._image = (image, t)
        return True

    def on_scan(self, t: float, T_odom_imu: np.ndarray) -> None:
        points = transform(T_odom_imu, self.core.lio.last_points_imu())
        self.window.add(t, np.delete(points, self.core.local.dynamic_index, 0))
        if self._image is None or t < self._image[1] + self.cfg.after:
            return
        (image, t_image), self._image = self._image, None
        m = camera_motion(self.core.lio, self.cam, t_image)
        if m is None:
            self._last = None           # nothing was stored, so the next image must not wait for new travel
            return
        view = render_view(image, self.cam, m[0], self.cfg.view, t_image)
        d = patch_depth(self.window.around(t_image, self.cfg.before, self.cfg.after), view, self.cfg.depth)
        if d.coverage < self.cfg.min_coverage:
            return
        self._ready.append(Observation(t_image, view, self.core.backend.current_id, d.points[d.valid], d.depth[d.valid], np.argwhere(d.valid)))
        if len(self._ready) > self.cfg.max_waiting:
            del self._ready[0]
            self.dropped += 1

    def take(self) -> Observation | None:
        """Next observation for the encoder."""
        return self._ready.pop(0) if self._ready else None

    def insert(self, o: Observation, features: np.ndarray) -> UpdateStats:
        """`features` is the (rows, cols, D) grid of `o.view.image`."""
        b = self.core.backend
        T = b.T_map_odom
        if o.keyframe < len(b.keyframes):
            k = b.keyframes[o.keyframe]
            T = k.T_map_imu @ inv(k.T_odom_imu)
        return self.memory.update(o.t, transform(T, o.points_odom.astype(float)), features[o.patches[:, 0], o.patches[:, 1]], o.depths, o.keyframe)
