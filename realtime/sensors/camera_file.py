"""Description of a camera in a TOML file: lens, timing, pose on the robot and how to open it.

    name = "forward"
    size = [1280, 800]
    model = "radtan"                       # pinhole | radtan | equidistant
    intrinsics = [640.1, 639.8, 641.2, 401.7]          # fx, fy, cx, cy [pixel], centre of the first pixel at 0, 0
    distortion = [-0.055, 0.065, 0.0, 0.0, -0.02]      # k1, k2, p1, p2, k3 (radtan) or k1..k4 (equidistant)
    time_offset = 0.0                      # added to the image stamps [s], from the calibration
    readout_time = 0.0                     # rolling shutter: first to last row [s]

    [pose]
    frame = "torso"                        # torso (URDF torso_link) | lidar (points of the MID-360) | imu (its inertial sensor)
    axes = "body"                          # body: x forward, y left, z up | optical: x right, y down, z forward
    xyz = [0.075, 0.0, 0.40]               # [m]
    rpy = [0.0, 0.2618, 0.0]               # [rad], fixed axes as in URDF; or quat_xyzw = [x, y, z, w]

    [source]                               # only read by the camera process, see `camera.py`
    driver = "realsense"

    [source.depth]                         # RealSense: also find what lies in front of the feet
    size = [848, 480]
    fps = 15

The calibration writes the pose in the `imu` frame, so its result does not depend on the drawing of the robot.
"""
from __future__ import annotations

import tomllib
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from realtime.config import g1
from realtime.geometry import inv, make

from .types import CameraModel

COEFFICIENTS = {"pinhole": (0,), "radtan": (4, 5), "equidistant": (4,)}
_KEYS = {"name", "size", "model", "intrinsics", "distortion", "time_offset", "readout_time", "pose", "source"}
_POSE = {"frame", "axes", "xyz", "rpy", "quat_xyzw"}


def _frame(name: str) -> np.ndarray:
    """Pose of a named frame in the LiDAR IMU frame."""
    return {"imu": np.eye(4), "lidar": g1.T_IMU_LIDAR, "torso": inv(g1.T_BODY_IMU) @ g1.T_PELVIS_TORSO}[name]


def _numbers(d: dict, key: str, lengths: tuple) -> np.ndarray:
    v = np.asarray(d[key], float).reshape(-1)
    if len(v) not in lengths or not np.isfinite(v).all():
        raise ValueError(f"{key} needs {' or '.join(map(str, lengths))} finite numbers, got {d[key]}")
    return v


def parse_camera(text: str) -> tuple[CameraModel, dict]:
    d = tomllib.loads(text)
    pose = d.get("pose", {})
    unknown = (set(d) - _KEYS) | (set(pose) - _POSE)
    if unknown:                                      # a misspelt key would otherwise leave a default in place
        raise ValueError(f"unknown keys {sorted(unknown)}")
    model = d.get("model", "pinhole")
    if model not in COEFFICIENTS:
        raise ValueError(f"model must be one of {sorted(COEFFICIENTS)}, got {model!r}")
    w, h = (int(v) for v in _numbers(d, "size", (2,)))
    fx, fy, cx, cy = _numbers(d, "intrinsics", (4,))
    if not (0.1 * w < fx < 20 * w and 0.8 < fx / fy < 1.25 and 0 < cx < w and 0 < cy < h):
        raise ValueError(f"intrinsics {d['intrinsics']} do not fit an image of {w} x {h}")
    D = _numbers(d, "distortion", COEFFICIENTS[model]) if model != "pinhole" else np.zeros(4)
    if ("rpy" in pose) == ("quat_xyzw" in pose):
        raise ValueError("the pose needs either rpy or quat_xyzw")
    if "rpy" in pose:
        R = g1.rpy(*_numbers(pose, "rpy", (3,)))
    else:
        q = _numbers(pose, "quat_xyzw", (4,))
        if abs(np.linalg.norm(q) - 1) > 1e-3:
            raise ValueError(f"quat_xyzw is not a rotation: {pose['quat_xyzw']}")
        R = Rotation.from_quat(q).as_matrix()
    axes = pose.get("axes", "optical")
    R = R @ {"optical": np.eye(3), "body": g1.R_BODY_OPTICAL}[axes]
    T = _frame(pose.get("frame", "imu")) @ make(R, _numbers(pose, "xyz", (3,)))
    offset, readout = float(d.get("time_offset", 0.0)), float(d.get("readout_time", 0.0))
    if abs(offset) > 1.0 or not 0 <= readout < 0.2:
        raise ValueError(f"time_offset {offset} or readout_time {readout} is not in seconds")
    K = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]])
    return CameraModel(str(d.get("name", "camera")), w, h, K, D, model, T, offset, readout), dict(d.get("source", {}))


def load_camera(path: str | Path) -> tuple[CameraModel, dict]:
    """The model and the table `source`."""
    try:
        return parse_camera(Path(path).read_text())
    except (ValueError, KeyError) as e:
        raise ValueError(f"{path}: {e if isinstance(e, ValueError) else f'missing {e}'}") from e


def named_camera(name: str, size: tuple = (640, 480)) -> CameraModel:
    """`forward` and `factory` are drawings, anything else is a file with a real camera, whose size it states itself."""
    nominal = {"forward": g1.forward_camera, "factory": g1.factory_camera}
    return nominal[name](*size) if name in nominal else load_camera(name)[0]


def format_camera(cam: CameraModel, source: dict | None = None, note: str = "") -> str:
    def value(v) -> str:
        if isinstance(v, bool):
            return "true" if v else "false"
        if isinstance(v, str):
            return '"' + v.replace("\\", "\\\\").replace('"', '\\"') + '"'
        if isinstance(v, (list, tuple, np.ndarray)):
            return "[" + ", ".join(value(x) for x in v) + "]"
        return repr(int(v)) if isinstance(v, (int, np.integer)) else repr(round(float(v), 9))

    K, T = cam.K, cam.T_imu_cam
    top = {"name": cam.name, "size": [cam.width, cam.height], "model": cam.model, "intrinsics": [K[0, 0], K[1, 1], K[0, 2], K[1, 2]]}
    if cam.model != "pinhole":
        top["distortion"] = cam.D
    top |= {"time_offset": cam.time_offset, "readout_time": cam.readout_time}
    pose = {"frame": "imu", "axes": "optical", "xyz": T[:3, 3], "quat_xyzw": Rotation.from_matrix(T[:3, :3]).as_quat()}
    lines = [f"# {s}" for s in note.splitlines()] + [f"{k} = {value(v)}" for k, v in top.items()]
    source = source or {}
    tables = [("pose", pose), ("source", {k: v for k, v in source.items() if not isinstance(v, dict)})] + [(f"source.{k}", v) for k, v in source.items() if isinstance(v, dict)]
    for name, table in tables:
        if table:
            lines += ["", f"[{name}]"] + [f"{k} = {value(v)}" for k, v in table.items()]
    return "\n".join(lines) + "\n"


def save_camera(path: str | Path, cam: CameraModel, source: dict | None = None, note: str = "") -> None:
    text = format_camera(cam, source, note)
    parse_camera(text)                               # never leave a file behind that cannot be read
    tmp = Path(str(path) + ".tmp")
    tmp.write_text(text)
    tmp.replace(path)
