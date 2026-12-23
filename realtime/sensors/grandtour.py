"""Reader for the GrandTour dataset (ETH RSL, ANYmal with an upside-down Livox MID-360).

The dataset is only used for validation: it is real legged-robot data with the same LiDAR model as the
G1, millimetre position ground truth and several colour cameras. Download instructions are in
docs/realtime/datasets.md. Nothing from the dataset is stored in this repository.
"""
from __future__ import annotations

import tarfile
from pathlib import Path

import numpy as np

from .types import CameraModel, ImageFrame, LidarScan

STANDARD_GRAVITY = 9.80665


def _matrix(entry: dict) -> np.ndarray:
    q, t = entry["rotation"], entry["translation"]
    x, y, z, w = (float(q[k]) for k in "xyzw")
    n = np.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    T = np.eye(4)
    T[:3, :3] = [
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ]
    T[:3, 3] = [float(t[k]) for k in "xyz"]
    return T


class GrandTourMission:
    def __init__(self, root: str | Path):
        import yaml

        self.root = Path(root)
        self._yaml = lambda name: yaml.safe_load((self.root / "metadata" / f"{name}.yaml").read_text())
        self.tf = self._yaml("tf")

    def group(self, name: str):
        import zarr

        base = self.root / "x" / name
        if not (base / name).exists():
            base.mkdir(parents=True, exist_ok=True)
            with tarfile.open(self.root / "data" / f"{name}.tar") as tar:
                tar.extractall(base, filter="data")
        return zarr.open(str(base / name), mode="r")

    # Everything is expressed relative to the Livox IMU, the body frame of the odometry.
    # The YAML files name box_base as the base frame, but the stored numbers map box_base coordinates
    # to the child frame (T_child_box). This was verified with the camera overlays and with the IMU
    # position in the Livox manual; the opposite reading puts the front camera on its side.
    def T_imu(self, frame: str) -> np.ndarray:
        return _matrix(self.tf["livox_imu"]) @ np.linalg.inv(_matrix(self.tf[frame]))

    @property
    def T_imu_lidar(self) -> np.ndarray:
        return self.T_imu("livox_lidar")

    def imu(self) -> np.ndarray:
        g = self.group("livox_imu")
        return np.column_stack([g["timestamp"][:], g["ang_vel"][:], g["lin_acc"][:]])

    def scans(self, start: int = 0, stop: int | None = None, chunk: int = 256):
        g = self.group("livox_points")
        n = g["points"].shape[0]
        stop = n if stop is None else min(stop, n)
        for a in range(start, stop, chunk):
            b = min(stop, a + chunk)
            xyz, tim, valid = g["points"][a:b], g["time"][a:b], g["valid"][a:b, 0]
            inten = g["intensity"][a:b]
            for i in range(b - a):
                m = int(valid[i])
                if m == 0:
                    continue
                t = tim[i, :m]  # nanoseconds since the epoch, float64
                t0 = float(t[0]) * 1e-9
                rel = ((t - t[0]) * 1e-9).astype(np.float32)
                yield LidarScan(t0, t0 + float(rel[-1]), xyz[i, :m], rel, inten[i, :m])

    def camera(self, name: str) -> CameraModel:
        info = self._yaml(f"{name}_caminfo")["camera_info"]
        return CameraModel(name, int(info["width"]), int(info["height"]), np.array(info["K"], float).reshape(3, 3),
                           np.array(info["D"], float), str(info["distortion_model"]), self.T_imu(name))

    def image_stamps(self, name: str) -> np.ndarray:
        return self.group(name)["timestamp"][:]

    def image(self, name: str, index: int, camera: CameraModel | None = None) -> ImageFrame:
        import cv2

        path = self.root / "img" / name / f"{index:06d}.jpeg"
        im = cv2.imread(str(path), cv2.IMREAD_COLOR)
        if im is None:
            raise FileNotFoundError(path)
        return ImageFrame(float(self.image_stamps(name)[index]), im, camera or self.camera(name))

    def prism(self) -> tuple[np.ndarray, np.ndarray]:
        """Leica total-station track of the prism on the sensor box: stamps and positions."""
        g = self.group("prism_position")
        return g["timestamp"][:], g["point"][:]

    def dlio(self) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Reference odometry shipped with the dataset (Hesai XT32 + tactical IMU): t, position, xyzw."""
        g = self.group("dlio_map_odometry")
        return g["timestamp"][:], g["pose_pos"][:], g["pose_orien"][:]
