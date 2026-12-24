"""Calibration on a synthetic textured room (simulation), plus forward kinematics against MuJoCo."""
from __future__ import annotations

import os
import re
from pathlib import Path

import cv2
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from realtime.benchmarks.calibration_grandtour import MovedCamera
from realtime.calibration.coarse import GyroIntegral, VisualRotations, coarse_calibration, visual_rotations
from realtime.calibration.kinematics import (WAIST_PITCH, WAIST_ROLL, WAIST_YAW, ArticulatedExtrinsic, JointHistory, UrdfModel, WaistConfig,
                                             body_from_joints, torso_from_waist)
from realtime.calibration.online import CameraTracker, Health, OnlineCalibrator, OnlineConfig, TrackerConfig, hold_unobservable, refine, solve_observable
from realtime.calibration.pairs import PairCalibrator, PairConfig
from realtime.calibration.state import CameraCalibration
from realtime.config.g1 import R_BODY_OPTICAL, T_BODY_IMU, T_TORSO_D435, T_TORSO_LIDAR, body_imu
from realtime.geometry import inv, make
from realtime.sensors.camera_utils import camera_motion, core_camera
from realtime.sensors.types import CameraModel

cv2.setNumThreads(1)  # small images: more threads only wait for each other on a busy machine
UNITREE = Path(os.environ.get("G1_DESCRIPTION") or "/nowhere")         # unitree_ros/robots/g1_description of github.com/unitreerobotics
SIZE = np.array([6.0, 5.0, 2.6])  # room, origin in the floor centre


class Trajectory:
    """Smooth walk with sway, given in closed form. state_at has the signature of _core.Lio.state_at."""

    def __init__(self, turning: bool = True):
        self.turning = turning

    def pose(self, t: float) -> np.ndarray:
        s = 1.0 if self.turning else 0.0
        R = Rotation.from_euler("ZYX", [s * 0.8 * np.sin(0.45 * t), s * 0.06 * np.sin(4.1 * t), s * 0.05 * np.sin(3.3 * t + 1)]).as_matrix()
        p = [0.8 * np.sin(0.3 * t) - 0.8, s * 0.6 * np.sin(0.41 * t), 1.2 + s * 0.02 * np.sin(8 * t)]
        return make(R, p)

    def state_at(self, t: float):
        h = 1e-4
        a, T, b = self.pose(t - h), self.pose(t), self.pose(t + h)
        return T, (b[:3, 3] - a[:3, 3]) / (2 * h), Rotation.from_matrix(a[:3, :3].T @ b[:3, :3]).as_rotvec() / (2 * h), 0.0


class Room:
    def __init__(self, seed: int = 0):
        rng, self.tex = np.random.default_rng(seed), []
        for _ in range(6):
            im = sum(a * cv2.resize(rng.random((n, n)).astype(np.float32), (1400, 1400), interpolation=cv2.INTER_CUBIC)
                     for n, a in ((12, 0.4), (45, 0.35), (120, 0.25)))
            self.tex.append(np.clip(40 + 170 * im, 0, 255))
        lo, hi = np.array([-3.0, -2.5, 0.0]), np.array([3.0, 2.5, 2.6])
        self.planes = [(k, v) for k in range(3) for v in (lo[k], hi[k])]
        self.lo, self.hi = lo, hi

    def texture(self, face: int, p: np.ndarray) -> np.ndarray:
        u, v = [c for c in range(3) if c != self.planes[face][0]]
        x, y = (200 * (p[..., c] - self.lo[c] + 0.1) for c in (u, v))  # 5 mm per texel
        return cv2.remap(self.tex[face], x.astype(np.float32), y.astype(np.float32), cv2.INTER_LINEAR)

    def render(self, cam: CameraModel, T: np.ndarray) -> np.ndarray:
        v, u = np.mgrid[0:cam.height, 0:cam.width]
        d = np.stack([(u - cam.K[0, 2]) / cam.K[0, 0], (v - cam.K[1, 2]) / cam.K[1, 1], np.ones(u.shape)], -1) @ T[:3, :3].T
        o, best, out = T[:3, 3], np.full(u.shape, np.inf), np.zeros(u.shape, np.float32)
        for f, (k, value) in enumerate(self.planes):
            with np.errstate(divide="ignore", invalid="ignore"):
                s = (value - o[k]) / d[..., k]
            p = o + np.where(np.isfinite(s), s, 0)[..., None] * d
            q = np.delete(p, k, -1)
            m = (s > 0) & (s < best) & (q > np.delete(self.lo, k) - 1e-6).all(-1) & (q < np.delete(self.hi, k) + 1e-6).all(-1)
            best[m] = s[m]
            out = np.where(m, self.texture(f, p), out)
        return np.clip(out, 0, 255).astype(np.uint8)

    def cloud(self, rng: np.random.Generator, n: int = 30000) -> np.ndarray:
        p = self.lo + rng.random((n, 3)) * (self.hi - self.lo)
        for i, (k, v) in enumerate(self.planes):
            p[i::6, k] = v
        return (p + rng.normal(0, 0.003, p.shape)).astype(np.float32)


TRUE = CameraCalibration(make(Rotation.from_euler("y", 12, degrees=True).as_matrix() @ R_BODY_OPTICAL, [0.06, 0.02, -0.05]), 0.012)
CAMERA = CameraModel("synthetic", 320, 240, np.array([[200.0, 0, 159.5], [0, 200, 119.5], [0, 0, 1]]),
                     T_imu_cam=TRUE.T_imu_cam, time_offset=0.012)


@pytest.fixture(scope="module")
def room():
    return Room()


def views(room: Room, traj: Trajectory, times: np.ndarray, gain: bool = True):
    rng = np.random.default_rng(1)
    for t in times:
        im = room.render(CAMERA, traj.pose(t + TRUE.time_offset) @ TRUE.T_imu_cam).astype(np.float32)
        if gain:
            im = im * rng.uniform(0.6, 1.1) + rng.normal(0, 1.5, im.shape)
        yield float(t), np.clip(im, 0, 255).astype(np.uint8), room.cloud(rng)


CONFIG = PairConfig(points=500, bin_px=12, max_partners=3)


def filled(room: Room, traj: Trajectory, times: np.ndarray) -> PairCalibrator:
    pc = PairCalibrator(CAMERA, traj, CONFIG)
    for t, im, cloud in views(room, traj, times):
        pc.add(im, t, cloud)
    return pc


def test_state_round_trip():
    d = np.array([0.02, -0.03, 0.01, 0.01, 0.02, -0.03, 0.004, 0.002])
    assert np.allclose(TRUE.plus(d).minus(TRUE), d, atol=1e-12)


def test_jacobian_matches_colour_map_convention(room):
    """The derivative of the pixel position with respect to d, against finite differences of the projection."""
    traj = Trajectory()
    X = (traj.pose(3.0) @ TRUE.T_imu_cam @ [[0.4, -0.7], [-0.2, 0.3], [1.8, 2.5], [1, 1]])[:3].T.astype(np.float32)
    pc = PairCalibrator(CAMERA, traj)

    def pixels(c: CameraCalibration) -> np.ndarray:
        T = traj.pose(3.0 + c.time_offset) @ c.T_imu_cam
        return core_camera(CAMERA).project(((X - T[:3, 3]) @ T[:3, :3]).astype(np.float32)).astype(float)

    T, w, v, _ = camera_motion(traj, TRUE.apply(CAMERA), 3.0 + TRUE.time_offset)
    p = ((X - T[:3, 3]) @ T[:3, :3]).astype(np.float32)
    dp = -(np.cross(w, p) + v).astype(np.float32)
    for axis in range(2):
        g = np.zeros((2, 2))
        g[:, axis] = 1
        J = pc._chain(pc._surface_gradient(p, g[:, 0], g[:, 1]), p, dp, np.zeros(2))
        for k in range(7):
            h = np.eye(8)[k] * 2e-3
            numeric = (pixels(TRUE.plus(h)) - pixels(TRUE.plus(-h)))[:, axis] / 4e-3
            assert np.allclose(J[:, k], numeric, atol=0.02 * max(20.0, np.abs(numeric).max())), (axis, k)


def test_rolling_shutter_projection_and_its_derivative():
    """Against a projection that evaluates the trajectory at the time of every row."""
    traj, rng, t, n = Trajectory(), np.random.default_rng(0), 7.3, 40
    c = CameraCalibration(TRUE.T_imu_cam, TRUE.time_offset, 0.03)
    T = traj.pose(t + c.time_offset) @ c.T_imu_cam
    X = np.column_stack([rng.uniform(-0.8, 0.8, n), rng.uniform(-0.6, 0.6, n), rng.uniform(1.7, 4, n)]) @ T[:3, :3].T + T[:3, 3]

    def pixels(readout: float) -> np.ndarray:
        uv = np.full((n, 2), 119.5)
        for _ in range(10):
            for i in range(n):
                Q = traj.pose(t + c.time_offset + ((uv[i, 1] / CAMERA.height) - 0.5) * readout) @ c.T_imu_cam
                uv[i] = core_camera(CAMERA).project(((X[i] - Q[:3, 3]) @ Q[:3, :3]).astype(np.float32)[None])[0]
        return uv

    pc, g = PairCalibrator(CAMERA, traj), np.tile([0.0, 1.0], (n, 1))
    p, dp, uv, phase = pc._project(camera_motion(traj, c.apply(CAMERA), t + c.time_offset), c, X.astype(np.float32))
    expected = pixels(c.readout)
    assert np.abs(expected - pixels(0.0)).max() > 0.5 and np.abs(uv - expected).max() < 0.05
    J = pc._chain(pc._surface_gradient(p, g[:, 0], g[:, 1]), p, dp, phase)[:, 7]
    assert np.allclose(J, (pixels(0.032) - pixels(0.028))[:, 1] / 4e-3, atol=2.0)


def test_refine_recovers_injected_error(room):
    pc = filled(room, Trajectory(), np.arange(0, 12, 0.5))
    d = np.r_[np.radians([1.0, -1.0, 0.8]), 0.02, -0.01, 0.02, 0.015, 0]
    r = refine(pc, TRUE.plus(d), iterations=4)
    e = r.calibration.minus(TRUE)
    assert np.degrees(np.abs(e[:3])).max() < 0.15
    assert np.abs(e[3:6]).max() < 0.012
    assert abs(e[6]) < 0.002
    assert (np.abs(e[:7]) < 4 * r.sigma[:7]).all()


def test_pure_translation_is_reported_as_unobservable(room):
    """Straight motion at fixed attitude: time offset and the extrinsic translation cannot be separated."""
    pc = filled(room, Trajectory(turning=False), np.arange(0, 8, 0.5))
    r = refine(pc, TRUE, levels=(2, 1), iterations=2)
    assert len(r.unobservable) >= 1
    c = OnlineConfig()
    assert max(r.sigma[3:7] / np.array(c.prior_sigma)[3:7]) > 0.9


def test_tracker_converges_and_detects_a_moved_camera(room):
    traj, moved = Trajectory(), TRUE.plus(np.r_[np.radians([1.2, 0, 0]), np.zeros(5)])
    d = np.r_[np.radians([0.8, -0.8, 0.6]), 0.01, -0.01, 0.01, 0.01, 0]
    cfg = OnlineConfig(target_sigma=(0.0035,) * 3 + (0.03,) * 3 + (0.006, 0.01))
    tr = CameraTracker(PairCalibrator(CAMERA, traj, CONFIG), TRUE.plus(d), cfg, TrackerConfig(level_updates=4, monitor_groups=6))
    rng, health = np.random.default_rng(1), []
    for t in np.arange(0, 38, 0.5):
        actual = TRUE if t < 18 else moved
        s = tr.offer(room.render(CAMERA, traj.pose(t + TRUE.time_offset) @ actual.T_imu_cam), float(t), room.cloud(rng))
        health.append(s.health)
        if t == 17.5:
            e = s.calibration.minus(TRUE)
            assert s.health is Health.CONVERGED, s.reasons
            assert np.degrees(np.abs(e[:3])).max() < 0.2 and abs(e[6]) < 0.003
            assert not tr.changes
        if tr.changes and t > tr.changes[0] + 5:
            break
    assert len(tr.changes) == 1 and 18 <= tr.changes[0] <= 30
    assert Health.SUSPECT in health
    assert np.degrees(np.linalg.norm(tr.filter.x.minus(moved)[:3])) < 0.3


def test_tracker_withdraws_converged_when_images_stop_supporting_it(room):
    """A covered lens gives no pairs. A knock of 8 degrees is outside the range of the step test."""
    traj, cfg = Trajectory(), OnlineConfig(target_sigma=(0.0035,) * 3 + (0.03,) * 3 + (0.006, 0.01))
    tr = CameraTracker(PairCalibrator(CAMERA, traj, CONFIG), TRUE, cfg, TrackerConfig(level_updates=4, monitor_groups=6, stale_after=2.0))
    knocked, rng, health = TRUE.plus(np.r_[np.radians([8.0, 0, 0]), np.zeros(5)]), np.random.default_rng(1), {}
    for t in np.arange(0, 20.5, 0.5):
        c = TRUE if t < 16.5 else knocked
        covered = np.full((CAMERA.height, CAMERA.width), 12, np.uint8)
        im = covered if 14 <= t < 16.5 else room.render(CAMERA, traj.pose(t + c.time_offset) @ c.T_imu_cam)
        health[t] = tr.offer(im, float(t), room.cloud(rng)).health
    assert health[13.5] is Health.CONVERGED and health[16.0] is Health.TRACKING and health[20.0] is Health.SUSPECT


def test_a_plain_surface_is_no_mismatch(room):
    """Images without contrast resemble each other as little as unrelated ones do, because both differ by noise alone."""
    traj, limit = Trajectory(), TrackerConfig().max_mismatch
    for contrast, error, fits in ((1.0, 0.0, True), (1.0, 5.0, False), (0.1, 0.0, True)):
        pc, x = PairCalibrator(CAMERA, traj, CONFIG), TRUE.plus(np.r_[np.radians([error] * 3), np.zeros(5)])
        for t, im, cloud in views(room, traj, np.arange(4, 8, 0.5), gain=False):
            noise = np.random.default_rng(int(10 * t)).normal(0, 1.5, im.shape)
            pc.add(np.clip(120 + contrast * (im - 120.0) + noise, 0, 255).astype(np.uint8), t, cloud)
        pc.link(x, 1)
        assert (np.median([s.mismatch for s in pc.sums(x, 1)]) < limit) == fits, (contrast, error)


def test_unobservable_directions_return_to_the_start_value():
    prior = np.r_[np.full(3, 0.035), np.full(4, 0.04), 0.0]
    d = np.array([0.01, 0, 0, 0.005, 0.03, 0, 0.004, 0])
    x = hold_unobservable(TRUE.plus(d), TRUE, np.eye(8)[[4]], prior)
    assert np.allclose(x.minus(TRUE), np.where(np.arange(8) == 4, 0, d), atol=1e-12)


def test_keyframes_that_do_not_fit_are_refused(room):
    pc, cloud = PairCalibrator(CAMERA, Trajectory(), CONFIG), room.cloud(np.random.default_rng(0))
    with pytest.raises(ValueError):
        pc.add(np.zeros((480, 640), np.uint8), 0.0, cloud)
    pc.add(np.zeros((240, 320), np.uint8), 1.0, cloud)
    with pytest.raises(ValueError):
        pc.add(np.zeros((240, 320), np.uint8), 1.0, cloud)


def test_simulated_knock_has_the_stated_truth():
    """After the knock the true calibration of the benchmark is ref.plus(d), for the pose, the rates and the time."""
    traj, d = Trajectory(), np.array([0.02, -0.01, 0.03, 0.02, -0.01, 0.03, 0.015, 0])
    after = TRUE.plus(d)
    a = camera_motion(traj, TRUE.apply(CAMERA), 5.0 + TRUE.time_offset)
    b = camera_motion(MovedCamera(traj, TRUE, 4.0, d), after.apply(CAMERA), 5.0 + after.time_offset)
    assert all(np.allclose(x, y, atol=1e-6) for x, y in zip(a[:3], b[:3]))


def test_solver_drops_noise_curvature_and_respects_prior():
    rng = np.random.default_rng(0)
    H = np.zeros((20, 8, 8))
    H[:, 0, 0], H[:, 1, 1] = 1e6, 10.0  # rot_x well observed, rot_y carries only noise-level curvature
    noise = np.zeros_like(H)
    noise[:, 0, 0] = noise[:, 1, 1] = 100.0
    b = rng.normal(0, 1e3, (20, 8)) * np.r_[1, 1e-3, np.zeros(6)]
    b[:, 0] += 1e6 * 0.01
    prior = np.r_[0.03, 0.03, np.zeros(6)]
    s = solve_observable(H, b, noise, np.zeros(8), prior, 0.3)
    assert s.step[0] == pytest.approx(-0.01, abs=1e-3) and s.step[1] == 0
    assert np.sqrt(s.covariance[1, 1]) == pytest.approx(0.03) and np.sqrt(s.covariance[0, 0]) < 1e-3


def test_a_fixed_direction_is_neither_estimated_nor_counted():
    """The height is poorly known, as on flat ground. Without `fixed` it keeps the estimate from converging."""
    up, error, rng = np.r_[0, 0, 0, 0, -0.8, 0.6, 0, 0], np.r_[np.full(7, 0.01), 0], np.random.default_rng(0)
    rest = np.eye(8) - np.outer(up, up)
    H = rest @ np.diag([1e6, 1e6, 1e6, 1e5, 1e5, 1e5, 1e6, 0]) @ rest + 1e3 * np.outer(up, up)
    c, free = OnlineCalibrator(TRUE, OnlineConfig(fixed=tuple(up))), OnlineCalibrator(TRUE)
    for _ in range(20):
        noise = 300 * rng.normal(size=8)
        s, t = ([x.add(H, H @ x.x.minus(TRUE.plus(error)) + noise, 100.0, 100), x.update()][1] for x in (c, free))
    d = s.calibration.minus(TRUE)
    assert abs(up @ d) < 1e-9 and np.allclose(d, rest @ error, atol=2e-3)
    assert s.health is Health.CONVERGED and t.health is Health.TRACKING


def test_groups_with_outlying_cost_are_rejected():
    c = OnlineCalibrator(TRUE)
    H = np.eye(8)
    for _ in range(12):
        assert c.add(H, np.zeros(8), 100.0, 100)
    assert not c.add(H, np.zeros(8), 1000.0, 100)
    assert not c.add(H * np.nan, np.zeros(8), 100.0, 100)
    assert c.rejected == 2 and c.groups == 12


# -- coarse calibration -----------------------------------------------------------------------------------------------

def rates(axes: np.ndarray, offset: float, n: int = 300, noise: float = 0.01):
    rng = np.random.default_rng(2)
    t = np.arange(0, n * 0.1 + 2, 0.005)
    f = np.column_stack([np.sin(1.7 * t + k) * np.sin(0.31 * t + 2 * k) + 0.4 * np.sin(6.1 * t + k) for k in range(3)]) * axes
    gyro = GyroIntegral(t, f + rng.normal(0, 0.005, f.shape))
    t0 = 0.6 + 0.1 * np.arange(n)
    clean = GyroIntegral(t, f)
    v = clean.mean(t0 + offset, t0 + 0.1 + offset) @ TRUE.T_imu_cam[:3, :3] + rng.normal(0, noise, (n, 3))
    v[::17] += rng.normal(0, 0.5, v[::17].shape)  # failed image rotations
    return VisualRotations(t0, t0 + 0.1, v, np.full(n, 100)), gyro


def test_coarse_rotation_and_time():
    v, gyro = rates(np.array([0.15, 0.15, 0.6]), 0.083)
    r = coarse_calibration(v, gyro)
    assert r.ok, r.reasons
    assert r.time_offset == pytest.approx(0.083, abs=0.002)
    assert np.degrees(Rotation.from_matrix(TRUE.T_imu_cam[:3, :3].T @ r.R_imu_cam).magnitude()) < 1.0


def test_coarse_reports_ambiguous_time_offset():
    """A strictly periodic gait fits equally well one stride later; an offset outside the search range is not found."""
    t, t0 = np.arange(0, 34, 0.005), 1.2 + 0.1 * np.arange(300)
    f = np.column_stack([a * np.sin(2 * np.pi * 1.4 * k * t + k) for a, k in ((0.3, 1), (0.3, 2), (0.4, 1))])
    gyro, noise = GyroIntegral(t, f), np.random.default_rng(3).normal(0, 0.02, (300, 3))
    r = coarse_calibration(VisualRotations(t0, t0 + 0.1, gyro.mean(t0 + 0.05, t0 + 0.15) @ TRUE.T_imu_cam[:3, :3] + noise, np.full(300, 100)), gyro)
    assert not r.ok and r.lead < 0.03
    v, gyro = rates(np.array([0.15, 0.15, 0.6]), 0.083)
    assert coarse_calibration(v, gyro).lead > 0.1
    assert not coarse_calibration(v, gyro, limit=0.06).ok


def test_coarse_reports_single_axis_rotation():
    v, gyro = rates(np.array([0.0, 0.0, 0.6]), 0.02)
    r = coarse_calibration(v, gyro)
    assert not r.ok and r.axis_ratio < 0.05


def test_visual_rotations_from_images(room):
    traj, times = Trajectory(), np.arange(0, 2.5, 0.1)
    images = [im for _, im, _ in views(room, traj, times, gain=False)]
    v = visual_rotations(CAMERA, times, lambda i: images[i], range(len(times)))
    t = np.arange(-0.2, 6, 0.005)
    gyro = GyroIntegral(t, np.array([traj.state_at(x)[2] for x in t]))
    expected = gyro.mean(v.t0 + 0.012, v.t1 + 0.012) @ TRUE.T_imu_cam[:3, :3]
    assert len(v.t0) > 18
    assert np.median(np.linalg.norm(v.rate - expected, axis=1)) < 0.03


# -- kinematics --------------------------------------------------------------------------------------------------------

def test_joint_history_interpolates_and_refuses_gaps():
    h = JointHistory(max_gap=0.02)
    for k in range(5):
        assert h.push(0.01 * k, np.array([k, 2.0 * k]))
    assert not h.push(0.03, np.zeros(2)) and not h.push(1.0, np.array([np.nan, 0]))
    q, rate = h.at(0.025)
    assert np.allclose(q, [2.5, 5.0]) and np.allclose(rate, [100, 200])
    assert h.at(-0.001) is None and h.at(0.2) is None
    h.push(0.2, np.zeros(2))
    assert h.at(0.1) is None


def test_body_from_joints():
    q = np.zeros(29)
    assert np.allclose(body_from_joints(q), T_BODY_IMU)
    q[[WAIST_YAW, WAIST_ROLL, WAIST_PITCH]] = 0.5, 0.2, -0.1
    locked, free = body_from_joints(q), body_from_joints(q, WaistConfig(locked=False))
    assert np.allclose(locked, make(Rotation.from_euler("z", 0.5).as_matrix()) @ T_BODY_IMU)
    assert not np.allclose(locked, free)
    with pytest.raises(ValueError):
        body_from_joints(np.zeros(12))
    q[WAIST_YAW] = 0.3
    assert np.allclose(body_from_joints(q), body_imu(0.3)) and np.allclose(body_imu(0.0), T_BODY_IMU)


def test_small_urdf_and_missing_joint():
    text = """<robot name="r"><link name="a"/><link name="b"/><link name="c"/>
      <joint name="j" type="revolute"><origin xyz="0 0 1" rpy="0 0 0"/><parent link="a"/><child link="b"/>
        <axis xyz="0 0 2"/><limit lower="-1" upper="1"/></joint>
      <joint name="f" type="fixed"><origin xyz="1 0 0"/><parent link="b"/><child link="c"/></joint></robot>"""
    m = UrdfModel.from_string(text)
    assert np.allclose(m.transform("a", "c", {"j": np.pi / 2})[:3, 3], [0, 1, 1])
    assert np.allclose(m.transform("c", "a", {"j": 0.3}), inv(m.transform("a", "c", {"j": 0.3})))
    assert m.moving_joints("a", "c") == ["j"] and m.moving_joints("b", "c") == []
    with pytest.raises(KeyError):
        m.transform("a", "c")


def test_articulated_extrinsic_rate():
    text = """<robot name="r"><joint name="neck" type="revolute"><origin xyz="0 0 0.3"/><parent link="torso"/><child link="head"/>
      <axis xyz="0 1 0"/></joint></robot>"""
    h = JointHistory()
    for k in range(20):
        h.push(0.01 * k, np.array([0.8 * 0.01 * k]))
    T_link_cam = make(R_BODY_OPTICAL, [0.1, 0, 0])
    T, w, v = ArticulatedExtrinsic(UrdfModel.from_string(text), ["neck"], h, "torso", "head", np.eye(4), T_link_cam).at(0.105)
    assert np.allclose(w, R_BODY_OPTICAL.T @ [0, 0.8, 0], atol=1e-6)
    assert np.allclose(np.linalg.norm(v), 0.08, atol=1e-6)
    assert np.allclose(T[:3, 3], [0.1 * np.cos(0.084), 0, 0.3 - 0.1 * np.sin(0.084)])


@pytest.mark.skipif(not UNITREE.exists(), reason="official G1 description is not available on this machine")
def test_forward_kinematics_against_mujoco():
    mujoco = pytest.importorskip("mujoco")
    urdf = UrdfModel.from_file(UNITREE / "g1_29dof_rev_1_0.urdf")
    # Meshes are not needed for kinematics and are slow to load.
    xml = re.sub(r"<mesh [^>]*/>|<geom [^>]*mesh=[^>]*/>", "", (UNITREE / "g1_29dof_rev_1_0.xml").read_text())
    m = mujoco.MjModel.from_xml_string(xml)
    d, rng = mujoco.MjData(m), np.random.default_rng(0)

    def pose(name: str) -> np.ndarray:
        b = d.body(name)
        return make(b.xmat.reshape(3, 3).copy(), b.xpos.copy())

    for _ in range(20):
        q = {}
        for i in range(m.njnt):
            if m.jnt_type[i] == mujoco.mjtJoint.mjJNT_HINGE:
                q[m.joint(i).name] = d.qpos[m.jnt_qposadr[i]] = rng.uniform(*m.jnt_range[i])
        mujoco.mj_kinematics(m, d)
        for i in range(1, m.nbody):
            name = m.body(i).name
            assert np.allclose(inv(pose("pelvis")) @ pose(name), urdf.transform("pelvis", name, q), atol=5e-6), name
        w = [q[f"waist_{a}_joint"] for a in ("yaw", "roll", "pitch")]
        assert np.allclose(torso_from_waist(*w), urdf.transform("pelvis", "torso_link", q), atol=1e-12)
    # Both sensors sit on the torso; the locked waist still turns about yaw.
    assert urdf.moving_joints("mid360_link", "d435_link") == []
    assert np.allclose(urdf.transform("mid360_link", "d435_link"), inv(T_TORSO_LIDAR) @ T_TORSO_D435, atol=1e-6)
    locked = UrdfModel.from_file(UNITREE / "g1_29dof_lock_waist_rev_1_0.urdf")
    assert locked.moving_joints("pelvis", "torso_link") == ["waist_yaw_joint"]
