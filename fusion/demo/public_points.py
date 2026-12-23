"""Co-register the two existing offline previews. Read data only, never JavaScript."""

import base64
import json
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[2]

# Zero-based indices into these particular HTML previews, not the full scans.
# The two floor seed lists are independent; there is no pairwise matching here.
VIDEO_FLOOR = [119295, 103577, 57243, 120395]
LIDAR_FLOOR = [207819, 291200, 117864, 44102, 216930]

# Name, role, visual point near the base, laser point on the upright.
LANDMARKS = [
    ("隔断 1 · 黑边", "fit", 36370, 129898),
    ("隔断 2 · 黑边", "fit", 64057, 39744),
    ("隔断 3 · 黑边", "fit", 45987, 167388),
    ("隔断 1 · 白框", "check", 65852, 51393),
    ("隔断 2 · 白框", "check", 81724, 313711),
    ("隔断 4 · 黑边", "check", 109180, 246219),
]


def previews(root):
    """Decode the formats emitted by build.py and map2/show_map.py."""
    raw = (root / "examples/office.html").read_bytes()
    packed = raw.split(b'const raw = atob("', 1)[1].split(b'"', 1)[0]
    xyzi = np.frombuffer(base64.b64decode(packed), dtype="<i2").reshape(-1, 4)
    lidar = xyzi[:, :3].astype(float) / 1000

    html = (root / "map2/results/office.html").read_bytes()
    model = json.loads(html.split(b"const model=", 1)[1].split(b";", 1)[0])
    xyzrgb = np.asarray(model["p"])
    # Each camera contains centre, forward, right, up in the viewer's frame.
    cameras = np.asarray([row[2] for row in model["c"]])
    return lidar, xyzrgb[:, :3], xyzrgb[:, 3:].astype(np.uint8), cameras


def floor_frame(points, seeds, radius):
    """Estimate an origin and a rotation from the preview into a level frame."""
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


def load():
    """Return metric coordinates in the static LiDAR frame and RGB in [0,255]."""
    lidar, points, rgb, cameras = previews(ROOT)
    src = floor_frame(points, VIDEO_FLOOR, 0.04)  # Display units, about 24 cm here.
    dst = floor_frame(lidar, LIDAR_FLOOR, 0.25)
    visual_refs = points[[row[2] for row in LANDMARKS]]
    targets, support = zip(*(foot(lidar, row[3], dst) for row in LANDMARKS))
    targets = np.array(targets)
    fit = np.array([row[1] == "fit" for row in LANDMARKS])
    scale, R, t = floor_similarity(visual_refs[fit], targets[fit], src, dst)

    def transform(xyz):
        return scale * (xyz @ R.T) + t

    visual = transform(points)
    trajectory = transform(cameras[:, 0])
    forward = cameras[:, 1] @ R.T
    forward /= np.linalg.norm(forward, axis=1, keepdims=True)
    projected = transform(visual_refs)
    err = 100 * np.linalg.norm(projected - targets, axis=1)
    anchors = [
        dict(
            name=name,
            role=role,
            lidar=targets[i].tolist(),
            visual=projected[i].tolist(),
            error_cm=float(err[i]),
            support=support[i],
        )
        for i, (name, role, _, _) in enumerate(LANDMARKS)
    ]
    stats = dict(
        scale_m_per_unit=scale,
        lidar_count=len(lidar),
        visual_count=len(points),
        frame_count=len(trajectory),
        visual_floor_support=src[2],
        lidar_floor_support=dst[2],
        fit_count=int(fit.sum()),
        check_count=int((~fit).sum()),
        fit_rmse_cm=float(np.sqrt(np.mean(err[fit] ** 2))),
        check_rmse_cm=float(np.sqrt(np.mean(err[~fit] ** 2))),
        check_max_cm=float(np.max(err[~fit])),
    )
    return dict(
        lidar=lidar,
        visual=visual,
        rgb=rgb,
        trajectory=trajectory,
        forward=forward,
        stats=stats,
        anchors=anchors,
    )


if __name__ == "__main__":
    result = load()
    print(json.dumps({k: result[k] for k in ("stats", "anchors")}, ensure_ascii=False, indent=2))
