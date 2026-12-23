"""Sensor messages shared by live drivers, replay readers and the simulator.

Units are SI. Stamps are seconds on one common clock (see synchronization/). Points are expressed in
the sensor frame; images are BGR uint8 arrays as delivered by OpenCV.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np


@dataclass(slots=True)
class ImuSamples:
    """Rows (t, gyro xyz [rad/s], specific force xyz [m/s^2])."""

    data: np.ndarray

    @property
    def stamp(self) -> float:
        return float(self.data[-1, 0])


@dataclass(slots=True)
class LidarScan:
    t0: float
    t_end: float
    xyz: np.ndarray  # (N, 3) float32, LiDAR frame
    rel_time: np.ndarray  # (N,) float32, seconds after t0
    intensity: np.ndarray | None = None

    @property
    def stamp(self) -> float:
        return self.t_end

    def split(self, parts: int) -> list["LidarScan"]:
        """Cuts a scan into equal time slices, which lowers latency when the driver sends long scans."""
        if parts <= 1:
            return [self]
        edges = np.linspace(0.0, self.t_end - self.t0, parts + 1)
        out = []
        for a, b in zip(edges[:-1], edges[1:]):
            last = b == edges[-1]
            m = (self.rel_time >= a) & ((self.rel_time <= b) if last else (self.rel_time < b))
            out.append(LidarScan(self.t0 + a, self.t0 + b, self.xyz[m], self.rel_time[m] - np.float32(a),
                                 None if self.intensity is None else self.intensity[m]))
        return out


@dataclass(slots=True)
class CameraModel:
    """Pinhole camera with optional distortion. `T_imu_cam` maps camera (RDF) points to the IMU frame."""

    name: str
    width: int
    height: int
    K: np.ndarray
    D: np.ndarray = field(default_factory=lambda: np.zeros(4))
    model: str = "pinhole"  # pinhole | radtan | equidistant
    T_imu_cam: np.ndarray = field(default_factory=lambda: np.eye(4))
    time_offset: float = 0.0  # added to image stamps to get the middle of the exposure in the time of the odometry
    readout_time: float = 0.0  # rolling-shutter readout of the full frame, 0 for global shutter
    exposure_reference: float = 0.0  # stamp -> centre of exposure of the middle row


@dataclass(slots=True)
class ImageFrame:
    t: float
    image: np.ndarray
    camera: CameraModel
    exposure_time: float | None = None

    @property
    def stamp(self) -> float:
        return self.t
