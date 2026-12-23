"""Offline workflow contract. A pinhole wall substitutes for model inference and sensor capture."""

import csv
import shutil
import subprocess
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from PIL import Image
from scipy.spatial.transform import Rotation

import pipeline
import prepare_replay
from edge_plan import grid_from_points
from sitefusion.catalog import Catalog, write_json
from sitefusion.data import Dataset, read_json
from sitefusion.paint import paint
from sitefusion.poi import lookup, publish


def wall_clip(folder):
    """Camera looks along +Y, translates 5 cm per video frame. Wall is 2 m away (40 px/m)."""
    video, lidar, job = folder / "walk.mkv", folder / "mobile.npy", folder / "job"
    frames = np.full((9, 90, 160), 40, "u1")
    anchors = []
    for i, (du, dv) in enumerate([(-32, -20), (32, -20), (32, 20), (-32, 20), (16, 0), (-16, 0)]):
        u, v = 80 + du, 45 + dv
        anchors.append(
            dict(
                name=f"corner-{i}",
                role="fit" if i < 4 else "check",
                lidar_xyz=[0.025 + du / 40, 2.025, 1.5 - dv / 40],
                views=[[f, (u - 4 * (f - 1)) / 160, v / 90] for f in (2, 5)],
            )
        )
        for k, frame in enumerate(frames):
            frame[v - 2 : v + 3, u - k * 2 - 2 : u - k * 2 + 3] = 130
    # This marker is independent of both the fit and the held-out corners.
    for k, frame in enumerate(frames):
        frame[41:50, 76 - k * 2 : 85 - k * 2] = 240
    subprocess.run(
        [
            "ffmpeg",
            "-v",
            "error",
            "-f",
            "rawvideo",
            "-pix_fmt",
            "gray",
            "-s",
            "160x90",
            "-r",
            "10",
            "-i",
            "pipe:0",
            "-c:v",
            "ffv1",
            str(video),
        ],
        input=frames.tobytes(),
        check=True,
    )

    # A 5 cm wall lattice, three ground returns per cell and one low obstacle on the direct route.
    x, z = np.mgrid[-40:49, -22:23].reshape(2, -1)
    wall = np.column_stack([0.025 + x / 20, np.full(x.size, 2.025), 1.5 + z / 20])
    x, y = np.mgrid[-10:20, -10:43].reshape(2, -1)
    floor = np.column_stack([0.025 + x / 20, 0.025 + y / 20, np.zeros(x.size)])
    points = np.vstack([wall, floor, floor + [0.01, 0, 0], floor - [0.01, 0, 0], [0.125, 0.525, 0.1]])
    np.save(lidar, points.astype("f4"))
    pipeline.prepare(video, lidar, job, site="clip", map_id="v1", region="东区", step=2)

    # Analytical Map2-compatible predictions. One visual unit is two metres.
    cfg = read_json(job / "alignment.json")
    cfg.update(first=2, anchors=anchors)
    write_json(job / "alignment.json", cfg)
    (job / "map2").mkdir()
    poses = np.tile(np.eye(4), (5, 1, 1))
    poses[:, 0, 3] = np.arange(5) * 0.05
    depth = np.ones((5, 90, 160), "f4")
    np.savez(
        job / "map2/000000_000005.npz",
        raw_indices=np.arange(5),
        poses_c2w=poses,
        intrinsics=np.tile([[80, 0, 80], [0, 80, 45], [0, 0, 1]], (5, 1, 1)),
        depth=depth,
        depth_conf=5 * depth,
    )
    return job


@unittest.skipUnless(shutil.which("ffmpeg") and shutil.which("ffprobe"), "requires FFmpeg and ffprobe")
class PipelineTest(unittest.TestCase):
    def test_clip_to_named_route(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            job = wall_clip(root)
            with (job / "frames.csv").open(encoding="utf-8") as f:
                rows = list(csv.DictReader(f))
            self.assertEqual([int(r["source_frame_0based"]) for r in rows], [0, 2, 4, 6, 8])
            np.testing.assert_allclose([float(r["pts_s"]) for r in rows], np.arange(5) / 5)

            fitted = root / "fit"
            quality = pipeline.fit_job(job, fitted)
            self.assertEqual(quality["eligible_count"], 4)
            self.assertEqual(quality["check_count"], 2)
            self.assertAlmostEqual(quality["scale_m_per_unit"], 2.0)
            self.assertLess(quality["check_rmse_m"], 1e-6)
            site = fitted / "site.json"
            ds = Dataset(site)
            np.testing.assert_allclose(ds.centres[:, 0], [0.125, 0.225, 0.325, 0.425])
            np.testing.assert_allclose(ds.depth, 2.0)
            paint(ds, ds.out)

            # Workbench numbers the trimmed frames 1–4. Simulate two independently marked views.
            cat = Catalog(ds)
            views = []
            for f in (1, 4):
                with Image.open(ds.frame_path(f)) as photo:
                    v, u = np.nonzero(np.asarray(photo.convert("L")) > 200)
                uv = [float(np.median(u)), float(np.median(v))]
                self.assertEqual(uv, [80 - 4 * f, 45])
                views.append(dict(frame=f, uv=uv, source="manual", state="accepted"))
            draft = cat.save(dict(name="标牌", region="东区", aliases=["白点"], views=views))
            self.assertEqual(publish([cat.read()])["objects"], [])
            cat.save(dict(draft, status="reviewed"))
            poi = publish([cat.read()])
            marker = lookup(poi["objects"], "东区白点")["matches"][0]
            np.testing.assert_allclose(marker["surface_xyz_m"], [0.025, 2.025, 1.5])
            self.assertIsNone(poi["navigation_goal"])
            with np.load(ds.out / "photo_source.npz") as colors:
                (index,) = np.flatnonzero(colors["lidar_row"] == poi["objects"][0]["lidar_row"])
                self.assertGreater(colors["rgb"][index].min(), 210)
                self.assertGreaterEqual(
                    abs(colors["image_id"][index] - colors["witness_frame"][index]), 2
                )

            grid = grid_from_points(ds.xyz, "v1", [-500, -500, 1000, 2150])
            stand = [0.125, 1.025]
            write_json(root / "grid.json", grid)
            write_json(root / "poi.json", poi)
            write_json(root / "stands.json", dict(map_id="v1", stand_m={marker["id"]: stand}))
            case = root / "case"
            prepare_replay.prepare(
                site,
                root / "poi.json",
                root / "stands.json",
                root / "grid.json",
                "东区白点",
                first=1,
                last=4,
                interval_s=0.2,
                radius_mm=100,
                out=case,
            )
            replay = read_json(case / "replay.json")
            route = read_json(case / replay["routes"][0])
            self.assertEqual(route["status"], "candidate")
            self.assertIsNone(route["navigation_goal"])
            self.assertEqual(route["path_m"][-1], stand)
            self.assertGreater(route["length_m"], 1.0)  # Detour around the low obstacle.
            self.assertGreaterEqual(route["min_grid_margin_mm"], 0)
            self.assertEqual(len(replay["observations"]), 4)
            for f, obs in enumerate(replay["observations"], 1):
                self.assertEqual((case / obs["rgb"]).read_bytes(), ds.frame_path(f).read_bytes())
                np.testing.assert_allclose(obs["position"], [0.025 + f / 10, 0.025, 1.5])
                forward = Rotation.from_quat(obs["rotation_xyzw"]).apply([1, 0, 0])
                np.testing.assert_allclose(forward, [0, 1, 0], atol=1e-6)
