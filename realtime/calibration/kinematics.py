"""Extrinsics that depend on joint angles.

On the standard G1 the MID-360 and the head camera are both fixed to `torso_link`, so T_lidar_cam does
not depend on any joint. What does change is the body frame: planning and control use the pelvis, and
the torso moves relative to it. The "locked waist" models lock roll and pitch only; waist yaw stays an
actuated joint in the official URDF, so its angle is needed on every robot. A camera on another link
(wrist, or the 2-DoF neck of newer heads) needs the joint angles at the exposure time of each image.
"""
from __future__ import annotations

import xml.etree.ElementTree as ET
from collections import deque
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from realtime.config.g1 import T_BODY_IMU, T_PELVIS_TORSO, rpy
from realtime.geometry import inv, make
from realtime.localization.leg_odometry import torso_in_pelvis

# Motor order of rt/lowstate for the 29-DoF robot (unitree_mujoco g1_joint_index_dds.md, unitree_sdk2 examples).
WAIST_YAW, WAIST_ROLL, WAIST_PITCH = 12, 13, 14


@dataclass(frozen=True, slots=True)
class Joint:
    name: str
    kind: str  # revolute | continuous | prismatic | fixed
    parent: str
    child: str
    T_parent_joint: np.ndarray
    axis: np.ndarray
    limits: tuple[float, float]
    mimic: tuple[str, float, float] | None = None  # source joint, multiplier, offset

    def motion(self, q: float) -> np.ndarray:
        if self.kind == "fixed":
            return self.T_parent_joint
        if self.kind == "prismatic":
            return self.T_parent_joint @ make(np.eye(3), self.axis * q)
        return self.T_parent_joint @ make(Rotation.from_rotvec(self.axis * q).as_matrix())


def _vector(text: str | None, default: Sequence[float]) -> np.ndarray:
    v = np.array([float(x) for x in text.split()] if text else default, float)
    if v.shape != (3,) or not np.isfinite(v).all():
        raise ValueError(f"expected three finite numbers, got {text!r}")
    return v


class UrdfModel:
    """Kinematic tree of a URDF. Inertia, meshes and collision shapes are ignored."""

    def __init__(self, joints: Sequence[Joint]):
        self.joints = {j.name: j for j in joints}
        self.parent_joint = {j.child: j for j in joints}
        if len(self.joints) != len(joints) or len(self.parent_joint) != len(joints):
            raise ValueError("duplicate joint name, or a link with two parents")
        self.links = {j.parent for j in joints} | set(self.parent_joint)
        self._chains: dict[tuple[str, str], tuple[list[Joint], list[Joint]]] = {}

    @classmethod
    def from_file(cls, path: str | Path) -> UrdfModel:
        return cls.from_string(Path(path).read_text())

    @classmethod
    def from_string(cls, text: str) -> UrdfModel:
        joints = []
        for e in ET.fromstring(text).findall("joint"):
            name, kind = e.get("name"), e.get("type")
            if kind not in ("revolute", "continuous", "prismatic", "fixed"):
                raise ValueError(f"joint {name}: unsupported type {kind}")
            o, a, lim, mim = e.find("origin"), e.find("axis"), e.find("limit"), e.find("mimic")
            xyz = _vector(None if o is None else o.get("xyz"), (0, 0, 0))
            ang = _vector(None if o is None else o.get("rpy"), (0, 0, 0))
            axis = _vector(None if a is None else a.get("xyz"), (1, 0, 0))
            if kind != "fixed":
                axis = axis / np.linalg.norm(axis)
            limits = (-np.inf, np.inf) if lim is None or kind == "continuous" else (float(lim.get("lower", 0)), float(lim.get("upper", 0)))
            joints.append(Joint(name, kind, e.find("parent").get("link"), e.find("child").get("link"), make(rpy(*ang), xyz), axis, limits,
                                None if mim is None else (mim.get("joint"), float(mim.get("multiplier", 1)), float(mim.get("offset", 0)))))
        return cls(joints)

    def _to_root(self, link: str) -> list[Joint]:
        if link not in self.links:
            raise KeyError(f"unknown link {link}")
        out = []
        while link in self.parent_joint:
            out.append(self.parent_joint[link])
            link = out[-1].parent
            if len(out) > len(self.joints):
                raise ValueError("the kinematic tree has a cycle")
        return out

    def chain(self, base: str, target: str) -> tuple[list[Joint], list[Joint]]:
        """Joints from the common ancestor to `base` and to `target`, both in root-to-leaf order."""
        key = (base, target)
        if key not in self._chains:
            a, b = self._to_root(base), self._to_root(target)
            while a and b and a[-1] is b[-1]:
                a.pop(), b.pop()
            if (a[-1].parent if a else base) != (b[-1].parent if b else target):
                raise ValueError(f"{base} and {target} are not connected")
            self._chains[key] = a[::-1], b[::-1]
        return self._chains[key]

    def moving_joints(self, base: str, target: str) -> list[str]:
        """Names of the joints T_base_target depends on; empty means that the transform is constant."""
        return [j.name if j.mimic is None else j.mimic[0] for part in self.chain(base, target) for j in part if j.kind != "fixed"]

    def transform(self, base: str, target: str, q: Mapping[str, float] | None = None) -> np.ndarray:
        """T_base_target. A moving joint that is missing in `q` is an error, not zero."""
        q = q or {}

        def product(joints: list[Joint]) -> np.ndarray:
            T = np.eye(4)
            for j in joints:
                if j.kind == "fixed":
                    T = T @ j.T_parent_joint
                    continue
                name, k, c = j.mimic or (j.name, 1.0, 0.0)
                if name not in q:
                    raise KeyError(f"T_{base}_{target} needs the angle of {name}")
                T = T @ j.motion(k * float(q[name]) + c)
            return T

        up, down = self.chain(base, target)
        return inv(product(up)) @ product(down)


class JointHistory:
    """Recent joint positions, interpolated to an exposure time."""

    def __init__(self, seconds: float = 2.0, max_gap: float = 0.02, max_extrapolation: float = 0.01):
        self.seconds, self.max_gap, self.max_extrapolation = seconds, max_gap, max_extrapolation
        self._rows: deque[tuple[float, np.ndarray]] = deque()

    def push(self, t: float, q: np.ndarray) -> bool:
        """Stores one sample. Samples that are not newer than the last one are dropped."""
        q = np.array(q, float)
        if not np.isfinite(q).all() or not np.isfinite(t) or (self._rows and t <= self._rows[-1][0]):
            return False
        self._rows.append((float(t), q))
        while self._rows[0][0] < t - self.seconds:
            self._rows.popleft()
        return True

    def at(self, t: float) -> tuple[np.ndarray, np.ndarray] | None:
        """(position, rate) at time t; None when the data around t is missing or too old to be trusted."""
        r = self._rows
        if len(r) < 2 or t < r[0][0] or t > r[-1][0] + self.max_extrapolation:
            return None
        k = len(r) - 1
        while k > 1 and r[k - 1][0] > t:
            k -= 1
        (ta, a), (tb, b) = r[k - 1], r[k]
        if tb - ta > self.max_gap:
            return None
        rate = (b - a) / (tb - ta)
        return a + rate * (t - ta), rate


def torso_from_waist(yaw: float, roll: float = 0.0, pitch: float = 0.0) -> np.ndarray:
    """T_pelvis_torso of the G1. Joint order in the URDF: yaw at the pelvis, then the offset, roll, pitch."""
    if not np.isfinite([yaw, roll, pitch]).all():
        raise ValueError("waist angles must be finite")
    return torso_in_pelvis(yaw, roll, pitch)


@dataclass(frozen=True)
class WaistConfig:
    locked: bool = True  # roll and pitch mechanically locked; their motor readings are invalid then
    zero: tuple[float, float, float] = (0.0, 0.0, 0.0)  # yaw, roll, pitch offsets, from the calibration


def body_from_joints(q29: np.ndarray, waist: WaistConfig = WaistConfig()) -> np.ndarray:
    """T_body_imu (body = pelvis, imu = MID-360 IMU) from the motor positions of rt/lowstate."""
    q = np.asarray(q29, float)
    if q.ndim != 1 or len(q) <= WAIST_PITCH:
        raise ValueError("expected the motor position vector of rt/lowstate")
    yaw = q[WAIST_YAW] - waist.zero[0]
    roll, pitch = (-waist.zero[1], -waist.zero[2]) if waist.locked else (q[WAIST_ROLL] - waist.zero[1], q[WAIST_PITCH] - waist.zero[2])
    return torso_from_waist(yaw, roll, pitch) @ inv(T_PELVIS_TORSO) @ T_BODY_IMU


@dataclass
class ArticulatedExtrinsic:
    """T_imu_cam(t) of a camera that is separated from the LiDAR by moving joints."""

    model: UrdfModel
    joint_names: Sequence[str]        # order of the vectors in `history`
    history: JointHistory
    imu_link: str
    camera_link: str
    T_link_imu: np.ndarray            # IMU frame in imu_link
    T_link_cam: np.ndarray            # optical frame in camera_link, from the calibration
    joint_delay: float = 0.0          # added to image times to express them on the clock of the joint states

    def at(self, t: float) -> tuple[np.ndarray, np.ndarray, np.ndarray] | None:
        """(T_imu_cam, omega, velocity): the rates are those of the camera relative to the IMU, in the camera
        frame. Add them to the rates that follow from the odometry before predicting blur or rolling shutter."""
        s = self.history.at(t + self.joint_delay)
        if s is None:
            return None
        q, rate = s

        def pose(x: np.ndarray) -> np.ndarray:
            T = self.model.transform(self.imu_link, self.camera_link, dict(zip(self.joint_names, x)))
            return inv(self.T_link_imu) @ T @ self.T_link_cam

        h = 1e-3
        T, D = pose(q), inv(pose(q - h * rate)) @ pose(q + h * rate)
        return T, Rotation.from_matrix(D[:3, :3]).as_rotvec() / (2 * h), D[:3, 3] / (2 * h)
