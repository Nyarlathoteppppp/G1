"""Unitree G1 geometry and default configuration.

Sources: official URDF `g1_29dof_mode_*` / `g1_23dof_rev_1_0` in unitreerobotics/unitree_ros and unitree_rl_gym
(sensor frames relative to torso_link) and the Livox MID-360 manual (IMU origin in the LiDAR frame).
These are nominal values. Every robot has to be calibrated; see docs/realtime/calibration.md.
"""
from __future__ import annotations

import math

import numpy as np

from realtime import _core
from realtime.geometry import inv, make, rot
from realtime.localization.leg_odometry import feet_in_pelvis, torso_in_pelvis
from realtime.runtime.core import CoreConfig
from realtime.sensors.types import CameraModel


def rpy(r: float, p: float, y: float) -> np.ndarray:
    """URDF convention: R = Rz(yaw) Ry(pitch) Rx(roll)."""
    return rot("z", y) @ rot("y", p) @ rot("x", r)


# torso_link origin in the pelvis frame for a waist at zero (0.054 m high on robots older than rev_1_0 / mode_10). The turn of
# the waist comes from the joint states, see `FrontEnd.on_waist`.
T_PELVIS_TORSO = make(np.eye(3), [-0.0039635, 0.0, 0.044])
# MID-360, mounted upside down in the head.
T_TORSO_LIDAR = make(rpy(math.pi, 0.0511207, 0.0), [0.0002835, 0.00003, 0.428434])
# IMU chip position in the MID-360 point-cloud frame, axes parallel (Livox manual).
T_LIDAR_IMU = make(np.eye(3), [0.011, 0.02329, -0.04412])
# Factory D435i: looks down by 47.6 degrees, so it sees the floor from 0.5 to 2.5 m and little else.
T_TORSO_D435 = make(rpy(0.0, 0.8307767, 0.0), [0.0576235, 0.01753, 0.42987])
# Camera optical frame (x right, y down, z forward) in a body-style frame (x forward, z up).
R_BODY_OPTICAL = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])

T_BODY_LIDAR = T_PELVIS_TORSO @ T_TORSO_LIDAR
T_BODY_IMU = T_BODY_LIDAR @ T_LIDAR_IMU
T_IMU_LIDAR = inv(T_LIDAR_IMU)
IMU_STAMP_DELAY = 0.0087          # MID-360: IMU stamps are later than point stamps; measured on public recordings, see BENCHMARKS.md [s]
STANDING_PELVIS_HEIGHT = 0.76     # walking posture of the reference policy [m], to be measured on the robot
WAIST_BENDS = (5,)                # `mode_machine` of robots whose waist can also roll and pitch (29 joints), to be checked on the robot


def feet_in_imu(leg_angles: np.ndarray, waist: tuple = (0.0, 0.0, 0.0)) -> np.ndarray:
    """Both soles in the MID-360 IMU frame. leg_angles: first 12 motors of rt/lowstate; waist: yaw, roll, pitch."""
    T = inv(torso_in_pelvis(*waist) @ T_TORSO_LIDAR @ T_LIDAR_IMU)
    return feet_in_pelvis(leg_angles) @ T[:3, :3].T + T[:3, 3]


def body_imu(yaw: float, roll: float = 0.0, pitch: float = 0.0) -> np.ndarray:
    """T_body_imu for the given angles of the waist."""
    return torso_in_pelvis(yaw, roll, pitch) @ T_TORSO_LIDAR @ T_LIDAR_IMU


def waist_angles(joints: np.ndarray, mode_machine: int | None) -> tuple[float, float, float]:
    """Yaw, roll, pitch from the positions of rt/lowstate. A locked waist can only turn, and its other two readings mean nothing."""
    yaw, roll, pitch = (float(v) for v in joints[12:15])
    return (yaw, roll, pitch) if mode_machine in WAIST_BENDS else (yaw, 0.0, 0.0)


def camera(name: str, T_torso_camera: np.ndarray, width: int, height: int, hfov_deg: float, readout: float = 0.0) -> CameraModel:
    f = 0.5 * width / math.tan(math.radians(hfov_deg) / 2)
    K = np.array([[f, 0, (width - 1) / 2], [0, f, (height - 1) / 2], [0, 0, 1]])
    T_body_cam = T_PELVIS_TORSO @ T_torso_camera @ make(R_BODY_OPTICAL)
    return CameraModel(name, width, height, K, T_imu_cam=inv(T_BODY_IMU) @ T_body_cam, readout_time=readout)


def factory_camera(width: int = 640, height: int = 480) -> CameraModel:
    """RealSense D435i colour stream in the factory pose: 69 x 42 degrees at 16:9; other formats are cut out of that at full height.
    The colour lens sits about 1.5 cm beside the origin used here, which the calibration has to find."""
    hfov = 2 * math.degrees(math.atan(width / height * math.tan(math.radians(42.0 / 2)))) if width / height < 1.7 else 69.0
    return camera("d435i_factory", T_TORSO_D435, width, height, hfov, readout=0.018)


def depth_camera() -> CameraModel:
    """Depth picture of the same RealSense: seen from its left lens, which is the origin of the URDF frame. The focal length of
    426 pixels is that of units in public recordings; every camera reports its own."""
    return camera("d435i_depth", T_TORSO_D435, 848, 480, math.degrees(2 * math.atan(424 / 426)))


def forward_camera(width: int = 640, height: int = 480, pitch_deg: float = 15.0, hfov_deg: float = 87.0) -> CameraModel:
    """Recommended additional camera: slightly tilted, wide enough to share its view with the LiDAR."""
    return camera("forward", make(rpy(0.0, math.radians(pitch_deg), 0.0), [0.075, 0.0, 0.40]), width, height, hfov_deg)


def self_filter() -> list:
    """Boxes around the robot's own body, in the LiDAR IMU frame. The narrow gap in the middle front stays
    unfiltered, so that something that touches the chest is still seen."""
    boxes = [  # x, y, z ranges in the body frame, z relative to the LiDAR
        ([-0.24, -0.26, -1.40], [0.20, 0.26, 0.10]),      # torso, pelvis, legs
        ([-0.34, 0.10, -0.80], [0.42, 0.44, 0.00]),       # left arm
        ([-0.34, -0.44, -0.80], [0.42, -0.10, 0.00]),     # right arm
    ]
    T = inv(T_BODY_IMU)
    out = []
    for lo, hi in boxes:
        c = np.array([[x, y, z + T_BODY_LIDAR[2, 3]] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])
        p = c @ T[:3, :3].T + T[:3, 3]
        out.append(_core.Box(p.min(0), p.max(0)))
    return out


# What a depth camera in the head sees of the robot: legs, feet that swing forward, forearms and hands. x, y, z in the body frame.
NEAR_BODY = ((-0.34, -0.46, T_BODY_LIDAR[2, 3] - 1.40), (0.45, 0.46, T_BODY_LIDAR[2, 3] + 0.10))


def limit_speed(c: CoreConfig, forward: float | None = None, turn: float | None = None) -> CoreConfig:
    """Lowers the speed limits of the planner and of the safety gate, for the first steps on a robot. It never raises them."""
    n, s = c.navigator, c.safety
    if forward is not None:
        if not s.min_speed < forward:
            raise ValueError(f"the robot does not walk slower than {s.min_speed} m/s, got a limit of {forward}")
        n.max_speed, s.max_vx, s.degraded_speed = min(n.max_speed, forward), min(s.max_vx, forward), min(s.degraded_speed, forward)
        n.local.max_vy, s.max_vy = min(n.local.max_vy, forward), min(s.max_vy, forward)
    if turn is not None:
        if not 0.1 <= turn:
            raise ValueError(f"turning needs at least 0.1 rad/s, got a limit of {turn}")
        n.max_yaw_rate, s.max_wz = min(n.max_yaw_rate, turn), min(s.max_wz, turn)
    return c


def core_config(**overrides) -> CoreConfig:
    c = CoreConfig()
    lio = c.lio
    lio.T_imu_lidar = T_IMU_LIDAR
    lio.T_body_imu = T_BODY_IMU
    lio.min_range = 0.25
    lio.self_filter = self_filter()
    c.T_body_imu = T_BODY_IMU
    c.imu_delay = IMU_STAMP_DELAY
    c.near.body = NEAR_BODY
    c.sensor_height = STANDING_PELVIS_HEIGHT + T_BODY_IMU[2, 3]
    for k, v in overrides.items():
        setattr(c, k, v)
    return c
