"""Floor-constrained Sim(3) for upright reference edges in two Z-up clouds."""

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation


def floor_frame(points, seeds, radius):
    """Estimate an origin and a rotation from the input into a level frame."""
    groups = cKDTree(points).query_ball_point(points[seeds], radius)
    patch = points[np.unique(np.concatenate(groups))]
    normal = np.linalg.eigh(np.cov(patch.T))[1][:, 0]
    if normal[2] < 0:
        normal = -normal
    level = Rotation.align_vectors([0, 0, 1], normal)[0].as_matrix()
    return patch.mean(0), level, len(patch)


def foot(lidar, seed, ground):
    """Use upright returns to estimate XY and intersect with the LiDAR floor."""
    origin, level, _ = ground
    nearby = np.linalg.norm(lidar[:, :2] - lidar[seed, :2], axis=1) <= 0.08
    upright = lidar[nearby & (lidar[:, 2] >= 0.1) & (lidar[:, 2] <= 1.5)]
    xy = np.median(upright[:, :2], axis=0)
    normal = level[2]
    z = origin[2] - (xy - origin[:2]) @ normal[:2] / normal[2]
    return np.r_[xy, z], len(upright)


def floor_similarity(source, target, src_ground, dst_ground):
    """Solve scale, yaw and planar translation after levelling both clouds."""
    src_origin, src_level, _ = src_ground
    dst_origin, dst_level, _ = dst_ground

    def planar(points, origin, level):
        x, y, _ = ((points - origin) @ level.T).T
        return x + 1j * y

    a = planar(source, src_origin, src_level)
    b = planar(target, dst_origin, dst_level)
    x, y = a - a.mean(), b - b.mean()
    # Least squares for b = c*a + t. The complex quotient encodes scale and yaw.
    c = np.vdot(x, y) / np.vdot(x, x)
    t = b.mean() - c * a.mean()
    scale = float(abs(c))
    yaw = np.array([[c.real, -c.imag, 0], [c.imag, c.real, 0], [0, 0, scale]]) / scale
    R = dst_level.T @ yaw @ src_level
    offset = dst_origin + dst_level.T @ [t.real, t.imag, 0] - scale * (R @ src_origin)
    return scale, R, offset


def camera_floor(clip):
    """Estimate the visible floor below upright cameras, in visual world coordinates."""
    rng = np.random.default_rng(1)
    down = clip.P[:, :3, 1].mean(0)
    norm = np.linalg.norm(down)
    if norm < 1e-8:
        raise ValueError("相机上下方向不一致，无法估计地面")
    down /= norm
    centre = np.median(clip.P[:, :3, 3], axis=0)
    samples = []
    n = max(1, 100000 // len(clip.P))
    for pose, k, z in zip(clip.P, clip.K, clip.Z):
        h, w = z.shape
        x, y = rng.integers(0, w, n), rng.integers(h // 2, h, n)
        pix = np.column_stack([x, y, np.ones(n)])
        valid = np.isfinite(z[y, x]) & (z[y, x] > 0)
        rays = pix[valid] @ np.linalg.inv(k).T
        samples.append((rays * z[y[valid], x[valid], None]) @ pose[:3, :3].T + pose[:3, 3])
    points = np.vstack(samples)
    if len(points) < 3:
        raise ValueError("画面下半部没有足够的地面深度")
    probes = points[rng.integers(len(points), size=6000)]
    tol = np.median(np.linalg.norm(probes - centre, axis=1)) * 0.005
    best = 0
    for _ in range(300):
        a, b, c = probes[rng.integers(len(probes), size=3)]
        axis = np.cross(a - b, a - c)
        length = np.linalg.norm(axis)
        if not length:
            continue
        axis /= length
        if abs(axis @ down) < 0.8:
            continue
        if axis @ down > 0:
            axis *= -1
        if (centre - a) @ axis <= 0:
            continue
        count = np.count_nonzero(np.abs((probes - a) @ axis) < tol)
        if count > best:
            best, up, offset = count, axis, -a @ axis
    if best < 3:
        raise ValueError("无法从画面下部估计相机下方的地面，请改用有地面覆盖的片段")
    for _ in range(3):
        subset = points[np.abs(points @ up + offset) < tol]
        if len(subset) < 3:
            raise ValueError("地面估计失去支撑，请检查画面中的地面")
        up = np.linalg.eigh(np.cov(subset.T))[1][:, 0]
        if up @ down > 0:
            up *= -1
        offset = -subset.mean(0) @ up
    level = Rotation.align_vectors([0, 0, 1], up)[0].as_matrix()
    return (subset.mean(0), level, len(subset)), float(len(subset) / len(points))
