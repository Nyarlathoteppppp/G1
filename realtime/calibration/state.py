"""Camera calibration state and its local coordinates, shared by all estimators.

d = [dtheta(3) drho(3) dt readout]: a right perturbation of T_imu_cam in the optical frame (x right,
y down, z forward), as in the normal equations of _core.ColorMap. A constant T_body_imu to the left of
T_imu_cam does not change d.
"""
from __future__ import annotations

from dataclasses import dataclass, replace

import numpy as np
from scipy.spatial.transform import Rotation

from realtime.geometry import make
from realtime.sensors.types import CameraModel

LABELS = ("rot_x", "rot_y", "rot_z", "trans_x", "trans_y", "trans_z", "time", "readout")
DISPLAY_UNITS = np.array([180 / np.pi] * 3 + [100.0] * 3 + [1000.0] * 2)  # deg, cm, ms
DIAGONAL = np.array([1.0, -1.0, 1.0]) / np.sqrt(3)


def injection(deg: float = 0.0, cm: float = 0.0, ms: float = 0.0) -> np.ndarray:
    """d of an error of this size for experiments. It acts on all three axes at once."""
    return np.r_[np.radians(deg) * DIAGONAL, 0.01 * cm * DIAGONAL[[0, 2, 1]], 1e-3 * ms, 0.0]


@dataclass(frozen=True)
class CameraCalibration:
    T_imu_cam: np.ndarray
    time_offset: float = 0.0  # added to image stamps
    readout: float = 0.0

    @classmethod
    def of(cls, cam: CameraModel) -> CameraCalibration:
        return cls(np.array(cam.T_imu_cam, float), float(cam.time_offset), float(cam.readout_time))

    def apply(self, cam: CameraModel) -> CameraModel:
        return replace(cam, T_imu_cam=self.T_imu_cam, time_offset=self.time_offset, readout_time=self.readout)

    def plus(self, d: np.ndarray) -> CameraCalibration:
        R, t = self.T_imu_cam[:3, :3], self.T_imu_cam[:3, 3]
        return CameraCalibration(make(R @ Rotation.from_rotvec(d[:3]).as_matrix(), t + R @ d[3:6]), self.time_offset + float(d[6]),
                                 self.readout + float(d[7]))

    def minus(self, ref: CameraCalibration) -> np.ndarray:
        """d with ref.plus(d) == self."""
        R = ref.T_imu_cam[:3, :3]
        return np.r_[Rotation.from_matrix(R.T @ self.T_imu_cam[:3, :3]).as_rotvec(), R.T @ (self.T_imu_cam[:3, 3] - ref.T_imu_cam[:3, 3]),
                     self.time_offset - ref.time_offset, self.readout - ref.readout]
