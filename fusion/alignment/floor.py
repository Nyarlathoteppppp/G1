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
