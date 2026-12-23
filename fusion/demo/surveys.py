"""Produce two small, analytic sites for exercising the file interfaces without recordings."""

import argparse
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw
from plyfile import PlyData, PlyElement

from sitefusion.catalog import write_json


def simulate_clip(base, name, scale, rotation, origin, color):
    """A phone moves parallel to a wall. Each reconstruction has its own unit length."""
    folder = base / name
    (folder / "frames").mkdir(parents=True)
    (folder / "map2").mkdir()
    # Focal length 40 px, wall depth 2 m. A 5 cm displacement shifts the image by 1 px.
    corners = [(-12, -10), (12, -10), (12, 10), (-12, 10), (-6, 2), (6, -2)]
    anchors = []
    for i, (dx, dy) in enumerate(corners):
        position = rotation @ [dx / 20, 2, 1.2 - dy / 20] + origin
        anchors.append(
            dict(
                name=f"mark-{i + 1}",
                role="fit" if i < 4 else "check",
                lidar_xyz=position.tolist(),
                views=[[f, (32 + dx - (f - 1)) / 64, (24 + dy) / 48] for f in (2, 6)],
            )
        )
    poses = np.tile(np.eye(4), (6, 1, 1))
    poses[:, 0, 3] = np.arange(6) * 0.05 / scale
    k = np.tile([[40, 0, 32], [0, 40, 24], [0, 0, 1]], (6, 1, 1))
    depth = np.full((6, 48, 64), 2 / scale, dtype="f4")
    np.savez(
        folder / "map2/000000_000006.npz",
        raw_indices=np.arange(6),
        poses_c2w=poses,
        intrinsics=k,
        depth=depth,
        depth_conf=np.full_like(depth, 5),
    )
    for i in range(6):
        image = Image.new("RGB", (64, 48), color)
        draw = ImageDraw.Draw(image)
        for dx, dy in corners:
            x, y = 32 + dx - i, 24 + dy
            draw.rectangle((x - 1, y - 1, x + 1, y + 1), fill="white")
        image.save(folder / f"frames/{i + 1:04d}.jpg", quality=95)
    return dict(site=name, frames=f"{name}/frames", map2=f"{name}/map2", first=2, anchors=anchors)


def generate(root):
    """One wall on a local frame, then two perpendicular walls with a shifted origin."""
    root = Path(root)
    root.mkdir(parents=True, exist_ok=False)
    x, z = np.mgrid[-40:41, 0:49].reshape(2, -1)
    wall = np.column_stack([x / 20, np.full(x.size, 2.0), z / 20])
    turn = np.array([[0, 1, 0], [-1, 0, 0], [0, 0, 1]])
    for name, origin, views in [
        ("wall", np.zeros(3), [(np.eye(3), 2.0, "#608caf")]),
        ("corner", np.array([8, -4, 0]), [(turn, 1.25, "#e29340"), (np.eye(3), 3.0, "#43826c")]),
    ]:
        base = root / name
        clips, points = [], []
        for i, (rot, scale, color) in enumerate(views, 1):
            clips.append(simulate_clip(base, f"clip{i}", scale, rot, origin, color))
            points.append(wall @ rot.T + origin)
        xyz = np.unique(np.vstack(points), axis=0)
        if name == "wall":
            filename = "mobile.npy"
            np.save(base / filename, xyz.astype("f4"))
        else:
            filename = "mobile.ply"
            vertices = np.empty(len(xyz), dtype=[(k, "<f8") for k in "xyz"] + [("intensity", "u1")])
            for k, values in zip("xyz", xyz.T):
                vertices[k] = values
            vertices["intensity"] = np.arange(len(xyz)) % 128
            PlyData([PlyElement.describe(vertices, "vertex")]).write(str(base / filename))
        write_json(base / "project.json", dict(map_id=name, lidar=filename, clips=clips))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path, help="New directory for the two example projects")
    target = parser.parse_args().out
    generate(target)
    for site in ("wall", "corner"):
        print(target / site / "project.json")
