"""Spatial memory, patch depth and goal resolution. Random features only; no model weights are needed."""
from __future__ import annotations

import os
import sys
from pathlib import Path

import numpy as np
import pytest

from realtime import _core
from realtime.geometry import inv, make, rot, transform
from realtime.semantic_memory.depth import PatchDepthConfig, PointWindow, View, ViewConfig, level_rotation, patch_depth, render_view
from realtime.semantic_memory.mapper import MapperConfig, SemanticMapper
from realtime.semantic_memory.memory import MemoryConfig, SpatialMemory, from_bf16, published_yaw, to_bf16
from realtime.semantic_memory.resolve import PointSight, ResolveStatus, Target, resolve
from realtime.sensors.types import CameraModel

OFFICIAL = Path(os.environ.get("LINGBOT_NAVI_SOURCE") or "/nowhere")    # clone of github.com/Robbyant/lingbot-navi
R_WORLD_CAM = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])  # looks along +x, z up
DIM = 16


def wall(x, y0, y1, z0, z1, step=0.03):
    y, z = np.meshgrid(np.arange(y0, y1, step), np.arange(z0, z1, step))
    return np.column_stack([np.full(y.size, x), y.ravel(), z.ravel()]).astype(np.float32)


def blank_view(T=None) -> View:
    K = np.array([[320.0, 0, 319.5], [0, 320.0, 239.5], [0, 0, 1]])
    return View(np.zeros((480, 640, 3), np.uint8), K, make(R_WORLD_CAM) if T is None else T, np.ones((15, 20), bool), 32)


def observations(n, seed, spread=3.0):
    r = np.random.default_rng(seed)
    return r.uniform(-spread, spread, (n, 3)).astype(np.float32), r.normal(size=(n, DIM)).astype(np.float32), r.uniform(0.5, 7, n).astype(np.float32)


# ---- patch depth ----------------------------------------------------------------------------------
def test_patch_depth_of_a_wall_and_coverage():
    d = patch_depth(wall(3.0, -10, 10, -10, 0.36), blank_view())   # like an inverted MID-360: nothing above +7 degrees
    assert np.allclose(d.depth[d.valid], 3.0, atol=1e-4)
    assert d.valid[7:].all() and not d.valid[:5].any()
    assert 0.5 < d.coverage < 0.75
    # The measured point must lie inside its own patch.
    v = 320 * -d.points[..., 2] / d.points[..., 0] + 240
    u = 320 * -d.points[..., 1] / d.points[..., 0] + 320
    r, c = np.nonzero(d.valid)
    assert (np.floor(v[r, c] / 32) == r).all() and (np.floor(u[r, c] / 32) == c).all()


def test_occluded_points_are_dropped():
    front, back = wall(2.0, -0.6, 0.6, -0.6, 0.6), wall(4.0, -4, 4, -3, 3)
    d = patch_depth(np.concatenate([back, front]), blank_view())
    centre = d.depth[6:9, 8:12]
    assert np.allclose(centre, 2.0, atol=1e-3) and d.hidden > 100
    assert np.isclose(d.depth[7, 0], 4.0, atol=1e-3)
    # A sparse front surface still hides the back because each point covers the point spacing.
    d = patch_depth(np.concatenate([back, front[::4]]), blank_view(), PatchDepthConfig(splat=0.1))
    assert np.allclose(d.depth[6:9, 8:12], 2.0, atol=1e-3)


def test_edges_never_take_a_surface_the_camera_cannot_see():
    """Boxes of 4 to 80 cm width seen by a scanner 0.3 m above the camera, which looks behind them. Every chosen point has to
    lie on a surface that is visible within a few pixels, never between two surfaces or behind the front one."""
    r = np.random.default_rng(1)
    boxes = [(np.array([-12.0, -12, -0.1]), np.array([12.0, 12, 0])), (np.array([9.0, -12, 0]), np.array([9.2, 12, 4])),
             (np.array([2.2, -2.5, 0]), np.array([2.3, -1.2, 1.3]))]       # only the scanner sees the wall over this dark screen
    for x, y, w, h in ((1.8, -0.7, 0.08, 1.4), (2.5, 0.6, 0.3, 0.9), (3.5, -1.8, 0.04, 2.0), (4.0, 1.9, 0.8, 1.1), (6.0, 0.0, 0.3, 1.8)):
        boxes.append((np.array([x - w / 2, y - w / 2, 0]), np.array([x + w / 2, y + w / 2, h])))

    def cast(o, d):
        t = np.full(len(d), np.inf)
        for lo, hi in boxes:
            a, b = (lo - o) / d, (hi - o) / d
            n, f = np.minimum(a, b).max(1), np.maximum(a, b).min(1)
            t = np.where((n <= f) & (n > 0), np.minimum(t, n), t)
        return t
    az, sz = r.uniform(-1.2, 1.2, 150000), np.sin(r.uniform(np.deg2rad(-52), np.deg2rad(7), 150000))
    c = np.sqrt(1 - sz ** 2)
    d = np.column_stack([c * np.cos(az), c * np.sin(az), sz])
    o = np.array([0.0, 0, 1.45])
    t = cast(o, d)
    pts = (o + d * np.minimum(t, 1e3)[:, None] + r.normal(0, 0.01, d.shape))
    screen = (np.abs(pts[:, 0] - 2.2) < 0.1) & (np.abs(pts[:, 1] + 1.85) < 0.75)
    pts = pts[(t < 15) & (~screen | (r.random(len(pts)) < 0.15))].astype(np.float32)        # few returns from the front surface
    v = blank_view(make(R_WORLD_CAM, [0.05, 0, 1.15]))
    p = patch_depth(pts, v)
    y, x = np.mgrid[0:480, 0:640]
    rays = np.column_stack([(x.ravel() - 319.5) / 320, (y.ravel() - 239.5) / 320, np.ones(x.size)])
    z = cast(v.T_ref_view[:3, 3], rays @ v.T_ref_view[:3, :3].T).reshape(480, 640)
    assert p.valid.sum() > 120 and p.hidden > 1000
    for q in transform(inv(v.T_ref_view), p.points[p.valid].astype(float)):
        a, b = int(round(320 * q[0] / q[2] + 319.5)), int(round(320 * q[1] / q[2] + 239.5))
        k = 2 + int(320 * 0.04 / q[2])                                     # range noise moves silhouettes by a few pixels
        near = z[max(0, b - k):b + k + 1, max(0, a - k):a + k + 1]
        assert np.abs(near - q[2]).min() < 0.17 + 0.04 * q[2]              # tolerance of the z-buffer plus noise


def test_outliers_do_not_set_the_patch_depth():
    pts = wall(3.0, -3, 3, -2, 2)
    stray = np.array([[1.0, 0.01, 0.01]], np.float32)
    d = patch_depth(np.concatenate([pts, stray]), blank_view(), PatchDepthConfig(splat=0.0))
    assert np.nanmin(d.depth) > 2.9


def test_empty_and_behind():
    for p in (np.zeros((0, 3), np.float32), wall(-3.0, -2, 2, -2, 2)):
        d = patch_depth(p, blank_view())
        assert d.coverage == 0 and np.isnan(d.depth).all()


@pytest.mark.parametrize("model,D", [("radtan", [-0.06, 0.003, -0.001, 0.0005]), ("equidistant", [-0.03, 0.002, -0.001, 0.0002])])
def test_rendered_view_removes_distortion_and_roll(model, D):
    """A dot at a known direction has to appear where the pinhole model of the view predicts it."""
    import cv2

    K = np.array([[492.0, 0, 480.0], [0, 492.0, 320.0], [0, 0, 1]])
    cam = CameraModel("c", 960, 640, K, np.array(D), model)
    T = make(rot("z", 0.7) @ R_WORLD_CAM @ rot("z", 0.12) @ rot("x", 0.1), [1.0, 2.0, 1.2])
    p_cam = np.array([[0.7, 0.35, 2.0]], np.float32)
    from realtime.sensors.camera_utils import core_camera

    uv = core_camera(cam).project(p_cam)[0]
    im = np.zeros((640, 960, 3), np.uint8)
    cv2.circle(im, (int(round(uv[0] * 16)), int(round(uv[1] * 16))), 4 * 16, (255, 255, 255), -1, cv2.LINE_AA, 4)
    v = render_view(im, cam, T)
    ys, xs = np.nonzero(v.image[..., 0] > 100)
    q = transform(inv(v.T_ref_view), transform(T, p_cam))[0]
    assert abs(xs.mean() - (v.K[0, 0] * q[0] / q[2] + v.K[0, 2])) < 0.6
    assert abs(ys.mean() - (v.K[1, 1] * q[1] / q[2] + v.K[1, 2])) < 0.6
    assert abs(v.T_ref_view[2, 0]) < 1e-9                                  # no roll
    assert np.allclose(v.T_ref_flu[:3, 0], v.T_ref_view[:3, 2])            # FLU x is the optical axis
    full = level_rotation(T[:3, :3], "full")
    assert abs((T[:3, :3] @ full)[2, 2]) < 1e-9
    assert np.isclose(np.linalg.det(full), 1.0)


def test_view_marks_patches_outside_the_real_image():
    cam = CameraModel("narrow", 640, 480, np.array([[640.0, 0, 319.5], [0, 640, 239.5], [0, 0, 1]]))   # 53 degrees
    v = render_view(np.full((480, 640, 3), 90, np.uint8), cam, make(R_WORLD_CAM), ViewConfig())
    assert v.patch_valid[7, 10] and not v.patch_valid[:, 0].any() and not v.patch_valid[0].any()
    assert not patch_depth(wall(3.0, -5, 5, -4, 4), v).valid[~v.patch_valid].any()


def test_point_window_is_bounded_and_timed():
    w = PointWindow(seconds=1.0, max_scans=5)
    for i in range(20):
        w.add(0.1 * i, np.full((3, 3), i, np.float32) + np.arange(3)[:, None])
    assert len(w._scans) == 5
    assert set(w.around(1.8, before=0.05, after=0.05)[:, 0]) == {18.0, 19.0, 20.0}
    assert len(w.around(50.0)) == 0


# ---- memory ---------------------------------------------------------------------------------------
def test_bf16_rounding():
    x = np.array([1.0, -2.5, 0.0, 3.14159, 1e-3, 65504.0], np.float32)
    y = from_bf16(to_bf16(x))
    assert np.allclose(x, y, rtol=2 ** -8)
    assert (from_bf16(to_bf16(y)) == y).all()
    torch = pytest.importorskip("torch", reason="torch is only needed for the bit-exact comparison")
    r = np.random.default_rng(0).normal(size=4096).astype(np.float32)
    assert (torch.from_numpy(r).to(torch.bfloat16).float().numpy() == from_bf16(to_bf16(r))).all()


def test_add_count_prefer_and_refresh():
    m = SpatialMemory(MemoryConfig(refresh_after=10.0), DIM)
    f = np.eye(DIM, dtype=np.float32)
    p = np.array([[0.1, 0.1, 0.1]], np.float32)
    m.update(0.0, p, f[:1], np.array([1.0]), 0, np.array([0.1]))
    assert (m.features[0] == f[0]).all()
    m.update(1.0, p, f[1:2], np.array([3.0]), 1, np.array([0.9]))          # preferred depth wins whatever its priority
    assert (m.features[0] == f[1]).all() and m.owners[0] == 1 and m.counts[0] == 2
    m.update(2.0, p, f[2:3], np.array([3.0]), 2, np.array([0.95]))
    assert (m.features[0] == f[1]).all()
    st = m.update(20.0, p, f[3:4], np.array([1.0]), 3, np.array([0.99]))   # long unseen: the scene may have changed
    assert st.refreshed == 1 and (m.features[0] == f[3]).all() and m.counts[0] == 1
    assert len(m) == 1 and m.last_seen[0] == 20.0
    m.update(15.0, p, f[4:5], np.array([1.0]), 3, np.array([0.999]))       # features that arrive late do not make the voxel older
    assert m.last_seen[0] == 20.0
    with pytest.raises(ValueError):
        m.update(1.0, p * np.nan, f[:1], np.array([1.0]))


def test_bounded_memory_evicts_the_oldest():
    m = SpatialMemory(MemoryConfig(max_voxels=300), DIM)
    for k in range(20):
        p, f, d = observations(60, k)
        m.update(float(k), p + np.float32(k * 0.8), f, d, k)
    assert len(m) <= 300 and m.last_seen.min() > 0.0 and m.last_seen.max() == 19.0
    assert len(m._slots) == len(m) and m.nbytes < 300 * (2 * DIM * 2 + 200)
    before = len(m)
    assert m.remove(m.last_seen < 18.0) == before - len(m)
    assert (m.last_seen >= 18.0).all()


def test_unsupported_voxels_are_found():
    m = SpatialMemory(feature_dim=DIM)
    p = np.array([[0, 0, 0], [3, 0, 0]], np.float32)
    m.update(0.0, p, np.ones((2, DIM), np.float32), np.ones(2))
    assert m.unsupported(p[:1] + 0.05).tolist() == [bool(x) for x in (m.positions[:, 0] > 1)]


def test_reanchor_moves_with_keyframes_and_merges():
    m = SpatialMemory(feature_dim=DIM)
    p, f, d = observations(200, 1)
    m.update(0.0, p, f, d, 0)
    n0, x0 = len(m), m.positions
    # The same place seen again after 0.5 m of drift, owned by another keyframe.
    drift = make(rot("z", 0.01), [0.5, 0.32 * 40, 0.0])
    m.update(1.0, transform(drift, x0), m.features, np.full(n0, 3.0), 1)
    two = len(m)
    merged = m.reanchor([np.eye(4), inv(drift)])
    assert two > n0 and merged >= two - n0 - 10 and len(m) == two - merged
    from scipy.spatial import cKDTree

    assert cKDTree(x0).query(m.positions)[0].max() < 1e-4
    assert m.counts.sum() >= 2 * n0 - 20
    keys = {tuple(k) for k in np.floor(m.positions / 0.32).astype(int)}
    assert len(keys) >= len(m) - 2                                       # rounding may split one on a face


def test_save_load_and_model_input(tmp_path):
    m = SpatialMemory(feature_dim=DIM)
    for k in range(3):
        m.update(float(k), *observations(150, k), k)
    m.save(tmp_path / "m.npz", "map-a")
    with pytest.raises(ValueError):
        SpatialMemory.load(tmp_path / "m.npz", "map-b")
    q = SpatialMemory.load(tmp_path / "m.npz", "map-a")
    a, b = m.model_input(), q.model_input()
    assert (a.memory_xyz == b.memory_xyz).all() and (a.memory_features == b.memory_features).all()
    assert np.allclose(transform(a.T_map_memory, a.memory_xyz.astype(float)), m.positions[a.index], atol=1e-5)
    assert np.allclose(a.memory_xyz.mean(0), 0, atol=1e-5) and np.allclose(a.T_memory_map @ a.T_map_memory, np.eye(4))
    for x in (m, q):                                                     # both continue in the same way
        x.update(9.0, *observations(150, 7), 9, np.linspace(0, 1, 150))
    assert (m.features == q.features).all()
    with pytest.raises(ValueError):
        SpatialMemory(feature_dim=DIM).model_input()


def test_identical_to_the_published_builder(tmp_path):
    """Same patches and same random numbers in, same voxels, features, order and transform out."""
    torch = pytest.importorskip("torch", reason="the published builder needs torch")
    if not (OFFICIAL / "lingbot_navi").is_dir():
        pytest.skip("no local clone of lingbot-navi")
    sys.path.insert(0, str(OFFICIAL))
    from lingbot_navi.spatial_memory.fusion import BestObservationAccumulator
    from lingbot_navi.spatial_memory.observations import ObservationBatch
    from lingbot_navi.spatial_memory.preparation import prepare_memory
    from lingbot_navi.spatial_memory.settings import PreparationSettings

    ref = BestObservationAccumulator(voxel_size=0.04, feature_dim=DIM, max_voxels=20000, preferred_min_depth=2.0,
                                     preferred_max_depth=5.0, generator=torch.Generator().manual_seed(3))
    ours = SpatialMemory(feature_dim=DIM)
    rng = torch.Generator().manual_seed(3)
    for k in range(12):
        p, f, d = observations(300, k, spread=0.5)                       # dense: many hits per fine voxel
        f = from_bf16(to_bf16(f))
        ref.update(ObservationBatch(torch.from_numpy(f), torch.from_numpy(p), None, torch.from_numpy(d), 300, 300))
        ours.update(float(k), p, f, d, k, torch.rand(300, generator=rng).numpy())
    r = ref.finalize()
    np.savez(tmp_path / "block.npz", xyz=r.positions, features=r.features)
    want, T = prepare_memory([tmp_path / "block.npz"], ["block_00"], "scene", preparation=PreparationSettings(), feature_dim=DIM)
    got = ours.write_model_input(tmp_path / "memory.npz")
    assert len(ours) < ref.num_voxels                                    # the reason for storing one fine voxel only
    assert got.memory_xyz.shape == want["memory_xyz"].shape
    assert (got.memory_features == want["memory_features"]).all()
    assert np.abs(got.memory_xyz - want["memory_xyz"]).max() < 1e-6
    assert np.allclose(got.T_memory_map, T[0], atol=1e-9) and (got.block_cu_seqlens == want["block_cu_seqlens"]).all()
    assert -np.pi <= published_yaw("scene", "block_00") <= np.pi


def test_mapper_places_late_features_after_a_loop_closure():
    from types import SimpleNamespace as NS

    cam = CameraModel("c", 640, 480, np.array([[320.0, 0, 319.5], [0, 320, 239.5], [0, 0, 1]]), T_imu_cam=make(R_WORLD_CAM))
    pose = {"T": np.eye(4)}
    pts = wall(3.0, -4, 4, -3, 0.4)
    core = NS(lio=NS(state_at=lambda t: (pose["T"], np.zeros(3), np.zeros(3), 0.0), last_points_imu=lambda: transform(inv(pose["T"]), pts)),
              local=NS(dynamic_index=np.zeros(0, int)), backend=NS(current_id=0, keyframes=[], T_map_odom=np.eye(4)))
    m = SemanticMapper(core, cam, MapperConfig(memory=MemoryConfig()), SpatialMemory(feature_dim=DIM))
    image = np.full((480, 640, 3), 100, np.uint8)
    m.on_scan(1.0, pose["T"])
    assert m.offer_image(image, 1.0) and m.take() is None                # waits for the scans after the exposure
    m.on_scan(1.4, pose["T"])
    o = m.take()
    assert o is not None and np.allclose(o.points_odom[:, 0], 3.0, atol=1e-4)
    assert not m.offer_image(image, 1.5)                                 # the view has not changed
    pose["T"] = make(None, [0.8, 0, 0])
    assert m.offer_image(image, 1.6)
    known, core.lio.state_at = core.lio.state_at, lambda t: None          # the pose of the image has been lost meanwhile
    m.on_scan(2.0, pose["T"])
    core.lio.state_at = known
    assert m.take() is None and m.offer_image(image, 2.1)                 # the view is still wanted
    core.backend.keyframes.append(NS(T_odom_imu=np.eye(4), T_map_imu=make(None, [0.0, 0.0, 1.0])))
    m.insert(o, np.ones((15, 20, DIM), np.float32))                      # keyframe 0 has been moved up by 1 m meanwhile
    # The wall ends at z = 0.4 m, so only the correction can put points above 1 m.
    assert len(m.memory) > 50 and 1.1 < m.memory.positions[:, 2].max() <= 1.41 and np.allclose(m.memory.positions[:, 0], 3.0, atol=1e-4)


# ---- goals ----------------------------------------------------------------------------------------
def room(door: bool = True):
    """8 x 6 m of free floor with a wall at x = 5 m, unknown beyond x = 7 m. Cell 0.05 m."""
    s = np.ones((120, 200), np.uint8)
    s[[0, -1]] = 2
    s[:, 0] = 2
    s[:, 98:102] = 2
    if door:
        s[90:112, 98:102] = 1
    s[:, 140:] = 0
    e = np.maximum(0, (_core.distance_transform((s >= 2).astype(np.uint8)) - 0.5) * 0.05).astype(np.float32)
    return s, e, np.zeros(2), 0.05


def test_resolve_reachable_target_faces_it():
    g = room()
    r = resolve(7, [Target(np.array([3.0, 3.0, 0.5]))], [1.0, 1.0], *g)
    assert r.ok and r.goal_id == 7
    d = np.array([3.0, 3.0]) - r.position
    assert 0.6 < np.linalg.norm(d) < 1.6 and abs(np.arctan2(d[1], d[0]) - r.yaw) < 1e-6
    big = resolve(7, [Target(np.array([3.0, 3.0, 0.5]) + np.random.default_rng(0).uniform(-0.6, 0.6, (200, 3)))], [1.0, 1.0], *g)
    assert np.linalg.norm(big.position - [3, 3]) > np.linalg.norm(d) + 0.2


def test_resolve_failures_are_named():
    g = room()
    assert resolve(1, [], [1, 1], *g).status is ResolveStatus.NO_TARGET
    u = resolve(1, [Target(np.array([8.0, 3.0, 0.5]))], [1.0, 1.0], *g)
    assert u.status is ResolveStatus.UNKNOWN_AREA and u.position is not None and 5 < u.position[0] < 7.0
    closed = room(door=False)
    assert resolve(1, [Target(np.array([6.0, 3.0, 0.5]))], [1.0, 1.0], *closed).status is ResolveStatus.UNREACHABLE
    s, _, o, c = room()
    s[40:80, 40:80] = 2                                                  # solid block, target in its middle
    e = np.maximum(0, (_core.distance_transform((s >= 2).astype(np.uint8)) - 0.5) * 0.05).astype(np.float32)
    t = Target(np.array([3.0, 3.0, 0.8]))
    assert resolve(1, [t], [1.0, 1.0], s, e, o, c).status in (ResolveStatus.OCCLUDED, ResolveStatus.NO_ROOM)
    s[:] = 2
    s[5:25, 5:25] = 1
    e = np.maximum(0, (_core.distance_transform((s >= 2).astype(np.uint8)) - 0.5) * 0.05).astype(np.float32)
    assert resolve(1, [t], [0.8, 0.8], s, e, o, c).status is ResolveStatus.NO_ROOM


def test_table_needs_the_3d_sight_line_and_a_wall_stays_blocked():
    s, _, o, c = room()
    s[50:70, 46:74] = 2                                                  # table 1.4 x 1.0 m at (3, 3)
    e = np.maximum(0, (_core.distance_transform((s >= 2).astype(np.uint8)) - 0.5) * 0.05).astype(np.float32)
    x, y = np.meshgrid(np.arange(2.3, 3.7, 0.04), np.arange(2.5, 3.5, 0.04))
    table = np.column_stack([x.ravel(), y.ravel(), np.full(x.size, 0.72)])
    cup = Target(np.array([3.0, 3.0, 0.80]))
    r = resolve(1, [cup], [1.0, 1.0], s, e, o, c, sight=PointSight(table))
    assert r.ok
    box = np.concatenate([wall(2.3, 2.5, 3.5, 0, 1.6), wall(3.7, 2.5, 3.5, 0, 1.6),
                          wall(0.0, 2.3, 3.7, 0, 1.6)[:, [1, 0, 2]] + [0, 2.5, 0], wall(0.0, 2.3, 3.7, 0, 1.6)[:, [1, 0, 2]] + [0, 3.5, 0]])
    assert not resolve(1, [cup], [1.0, 1.0], s, e, o, c, sight=PointSight(box)).ok


@pytest.mark.parametrize("table", [False, True])
@pytest.mark.parametrize("side", [(1.0, 0.0), (0.17, 0.98)], ids=["from the front", "along the wall"])
def test_a_thing_at_a_wall_is_looked_at_from_its_own_side(side, table):
    """The other room is nearer and known as well. From there the robot would take pictures of the wall."""
    s, _, o, c = room()
    if table:
        s[30:50, 102:118] = 2                                             # 0.8 x 1.0 m, the thing lies on it
    e = np.maximum(0, (_core.distance_transform((s >= 2).astype(np.uint8)) - 0.5) * 0.05).astype(np.float32)
    x, y = np.meshgrid(np.arange(5.1, 5.9, 0.04), np.arange(1.5, 2.5, 0.04))
    solid = np.concatenate([wall(5.0, 0.0, 4.4, 0, 2.0)] + [np.column_stack([x.ravel(), y.ravel(), np.full(x.size, 0.72)])] * table)
    p = np.array([5.2, 2.0, 0.85])
    assert resolve(1, [Target(p)], [3.0, 2.0], s, e, o, c, sight=PointSight(solid)).position[0] < 4.9
    r = resolve(1, [Target(p, side=np.array(side))], [3.0, 2.0], s, e, o, c, sight=PointSight(solid))
    assert r.ok and r.position[0] > 5.1


def test_a_near_place_is_better_than_none():
    s, _, o, c = room()
    s[:, 60:] = 2                                                        # 3 m wide
    e = np.maximum(0, (_core.distance_transform((s >= 2).astype(np.uint8)) - 0.5) * 0.05).astype(np.float32)
    t = Target(np.array([2.8, 0.3, 1.9]), distance=8.0)
    r = resolve(1, [t], [1.0, 3.0], s, e, o, c)
    assert r.ok and 0.8 < np.linalg.norm(r.position - t.points[:2]) < 6.5
    again = resolve(1, [Target(t.points, distance=8.0, tried=[r.position])], [1.0, 3.0], s, e, o, c)
    assert again.ok and np.linalg.norm(again.position - r.position) > 0.7


def test_known_ground_is_preferred_to_unknown():
    s, e, o, c = room(door=False)
    s[100:, 20:60], s[:100, 40:44] = 0, 2                                # a wall at 2 m, the way around it leads through the unknown ...
    s[2:12, 40:44] = 1                                                   # ... or through a door further away
    e = np.maximum(0, (_core.distance_transform((s >= 2).astype(np.uint8)) - 0.5) * 0.05).astype(np.float32)
    assert resolve(1, [Target(np.array([3.5, 4.0, 0.5]))], [1.0, 4.0], s, e, o, c).ok
    s[2:12, 40:44] = 2                                                   # the door is closed: then through the unknown
    e = np.maximum(0, (_core.distance_transform((s >= 2).astype(np.uint8)) - 0.5) * 0.05).astype(np.float32)
    assert resolve(1, [Target(np.array([3.5, 4.0, 0.5]))], [1.0, 4.0], s, e, o, c).ok


def test_best_of_several_targets():
    g = room()
    near, far = Target(np.array([2.5, 2.0, 0.5]), score=0.5), Target(np.array([6.0, 4.0, 0.5]), score=0.5)
    assert resolve(1, [far, near], [1.0, 1.0], *g).target_index == 1
    assert resolve(1, [far, near, Target(np.array([9.5, 3.0, 0.5]), score=5.0)], [1.0, 1.0], *g).target_index == 1


# ---- global model (small random network of the published classes) ----------------------------------
class _Tokenizer:
    names = ["<|scene|>", "<|3d_center|>", "<|3d_pose|>", "<|3d_trajectory|>", "<|vision_start|>", "<|vision_end|>", "<|image_pad|>"]
    eos_token_id = 9

    def __len__(self):
        return 40

    def convert_tokens_to_ids(self, t):
        return 10 + self.names.index(t)


def small_navi(torch):
    from transformers import Qwen3_5Config, Qwen3_5ForConditionalGeneration
    from lingbot_navi.navigation_transformer.model.configuration import ModelConfig
    from lingbot_navi.navigation_transformer.model.joint import LingBotNaviJointAdapter

    torch.manual_seed(0)
    text = dict(vocab_size=40, hidden_size=64, intermediate_size=96, num_hidden_layers=8, num_attention_heads=2, num_key_value_heads=1, head_dim=256,
                linear_num_value_heads=4, linear_num_key_heads=4, linear_key_head_dim=8, linear_value_head_dim=8,
                layer_types=(["linear_attention"] * 3 + ["full_attention"]) * 2)
    vision = dict(depth=1, hidden_size=32, intermediate_size=32, num_heads=2, out_hidden_size=64)
    model = Qwen3_5ForConditionalGeneration._from_config(Qwen3_5Config(text_config=text, vision_config=vision), attn_implementation="sdpa")
    cfg = ModelConfig(spatial_feature_dim=64, qwen_hidden_dim=64, qwen_num_layers=8, qwen_num_heads=2, qwen_num_key_value_heads=1, qwen_head_dim=256,
                      full_attention_layers=(3, 7), enforce_supported_shape=False)
    tok = _Tokenizer()
    protocol = dict(feedback_mode="text", lm_head_mode="split", max_context_tokens=512, token_ids={t: 0 for t in tok.names[:4]})
    adapter = LingBotNaviJointAdapter(model.model.language_model, root_model=model, tokenizer=tok, model_config=cfg, protocol=protocol)
    for m in adapter.modules():
        if type(m).__name__ == "LoRALinear":
            for b in m.lora_B.values():
                torch.nn.init.normal_(b.weight, std=0.05)
    return model.eval(), adapter.eval()


def test_incremental_prompt_equals_full_evaluation():
    """Text, image and trajectory tokens appended piece by piece give the hidden states of the published full pass."""
    torch = pytest.importorskip("torch", reason="needs torch")
    pytest.importorskip("transformers", reason="needs transformers")
    if not (OFFICIAL / "lingbot_navi").is_dir():
        pytest.skip("no local clone of lingbot-navi")
    sys.path.insert(0, str(OFFICIAL))
    from lingbot_navi.navigation_transformer.model.joint import Branch, insert_after
    from realtime.vision.lingbot_global import _incremental_run_branches

    _, adapter = small_navi(torch)
    with torch.inference_mode():
        n = 50
        spatial = dict(memory_xyz=torch.randn(n, 3) * 3, memory_features=torch.randn(n, 64), block_cu_seqlens=torch.tensor([0, n], dtype=torch.int32),
                       scene_block_cu_seqlens=torch.tensor([0, 1], dtype=torch.int32))
        spatial["_scene_cache"] = adapter._encode_scene_memories(spatial, torch.zeros(1))
        ids = torch.tensor([1, 2, 14] + [16] * 12 + [15] + [3, 4, 5, 6] * 20)   # text, image span, text longer than one 64-token chunk
        make_branch = lambda: Branch(ids.clone(), torch.randn(len(ids), 64, generator=torch.Generator().manual_seed(1)),
                                     torch.arange(len(ids))[None].expand(3, -1).clone(), 0)
        passes = []
        a, b = make_branch(), make_branch()
        run = _incremental_run_branches(adapter, passes)
        run([a], spatial)
        q = torch.randn(78, 64)
        for new, x in ((torch.tensor([7]), torch.randn(1, 64)), (torch.tensor([8, 3, 4]), torch.randn(3, 64)), (torch.full((78,), -1), q)):
            for br in (a, b):
                insert_after(br, br.ids.numel() - 1, new, x)
            out = run([a], spatial)[0][0]
        full = adapter._run_branches([b], spatial)[0][0]
        assert out.shape == (78, 64) and torch.allclose(out, full[-78:], atol=2e-4)
        assert [p[0] for p in passes] == [len(ids), 1, 3, 78]
        assert run([a], spatial)[0][0] is out                               # nothing appended: the last states are returned


def test_int8_linear_and_worker():
    torch = pytest.importorskip("torch", reason="needs torch")
    import time

    from realtime.vision.lingbot_global import Int8Linear, LatestOnlyWorker, crop_to_published_format

    rows = np.repeat(np.arange(480)[:, None], 640, 1)
    assert np.array_equal(crop_to_published_format(rows), rows[64:416]) and crop_to_published_format(rows[:320]).shape == (320, 640)

    w = torch.randn(300, 64)
    layer = Int8Linear(w)
    for n in (1, 5):
        x = torch.randn(1, n, 64).bfloat16()
        ref = x.float() @ w.T
        assert (layer(x).float() - ref).norm() / ref.norm() < 0.02
    slow = LatestOnlyWorker(lambda v: time.sleep(0.1) or 10 // v)
    ids = [slow.submit(v) for v in (1, 2, 5)]                               # the middle request is replaced or never started
    seen, end = [], time.monotonic() + 5
    while time.monotonic() < end and not (seen and seen[-1][0] == ids[-1]):
        r = slow.poll()
        seen += [r] if r else []
        time.sleep(0.005)
    assert seen[-1] == (ids[-1], 2) and slow.dropped >= 1
    k = slow.submit(0)
    while (r := slow.poll()) is None and time.monotonic() < end:
        time.sleep(0.005)
    assert r[0] == k and isinstance(r[1], ZeroDivisionError)
    slow.close()
