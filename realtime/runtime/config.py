"""Settings shared by the control process and the mapping process."""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from realtime import _core
from realtime.localization.leg_odometry import LegConfig
from realtime.mapping.backend import BackendConfig
from realtime.mapping.near_field import NearConfig
from realtime.navigation.navigator import NavigatorConfig
from realtime.safety.supervisor import SafetyConfig

from .search import SearchConfig, SemanticsConfig


@dataclass
class CoreConfig:
    lio: _core.LioConfig = field(default_factory=_core.LioConfig)
    local_map: _core.LocalMapConfig = field(default_factory=_core.LocalMapConfig)
    near: NearConfig = field(default_factory=NearConfig)
    color: _core.ColorMapConfig = field(default_factory=_core.ColorMapConfig)
    backend: BackendConfig = field(default_factory=BackendConfig)
    navigator: NavigatorConfig = field(default_factory=NavigatorConfig)
    safety: SafetyConfig = field(default_factory=SafetyConfig)
    legs: LegConfig = field(default_factory=LegConfig)
    semantics: SemanticsConfig = field(default_factory=SemanticsConfig)
    search: SearchConfig = field(default_factory=SearchConfig)
    T_body_imu: np.ndarray = field(default_factory=lambda: np.eye(4))  # body: x forward, z up, origin on the vertical robot axis
    sensor_height: float = 1.24           # expected LiDAR IMU height above the ground, only a first guess [m]
    clear_static_map: bool = True         # remove voxels of the coloured map that rays have passed through
    color_period: float = 0.4             # at most one fused image per camera and period [s]
    control_latency: float = 0.08         # time until a command changes the motion [s]
    drift_window: float = 5.0             # the local map lives about this long; drift within it is what planning feels [s]
    imu_delay: float = 0.0                # IMU stamps are later than LiDAR stamps by this; removed here, once, for everything [s]
    max_scan_time: float = 0.25           # longer or empty scans mean wrong time units in the driver [s]
    min_scan_points: int = 200
    max_point_rate: float = 1e6           # more points per second than any LiDAR of this class: the point times are too small [1/s]
    max_imu_gap: float = 0.1              # the odometry is not trusted across longer holes in the IMU stream [s]
    max_blind: float = 2.0                # after more than this without a usable scan the odometry starts anew and the map tells where it is [s]
