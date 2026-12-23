"""Two synthetic phone traversals, genuine single-clip registration and multi-clip rechecking."""

import csv
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

import numpy as np
from PIL import Image

from demo.build import site_points
from pipeline import fit_job
from sitefusion.catalog import write_json
from sitefusion.data import Dataset, read_json
from sitefusion.merge import merge_sites

from . import apply, prepare, solve


def fitted_wall(root):
    """Two independent clips, one visual unit = two metres. Normalised views use source IDs."""
    x, z = np.mgrid[-2:2:0.025, 0:2:0.025].reshape(2, -1)
    np.save(root / "wall.npy", np.column_stack((x, np.full_like(x, 2), z)))
    entries = []
    for name, direction in (("a", 1), ("b", -1)):
        job = root / f"job-{name}"
        (job / "frames").mkdir(parents=True)
        (job / "map2").mkdir()
        pose = np.tile(np.eye(4), (7, 1, 1))
        pose[:, :3, :3] = [[1, 0, 0], [0, 0, 1], [0, -1, 0]]
        pose[:, 0, 3] = direction * np.arange(7) * 0.05
        k = np.tile([[40, 0, 32], [0, 40, 24], [0, 0, 1]], (7, 1, 1))
        depth = np.ones((7, 48, 64), "f4")
        np.savez(
            job / "map2/000000_000007.npz",
            raw_indices=np.arange(7),
            poses_c2w=pose,
            intrinsics=k,
            depth=depth,
            depth_conf=5 * depth,
        )
        for f in range(1, 8):
            Image.new("RGB", (64, 48), "orange").save(job / f"frames/{f:04d}.jpg")
        anchors = []
        for i, (x, z) in enumerate(
            [(-0.5, 0.6), (0.5, 0.6), (-0.5, 1.4), (0.5, 1.4), (0.0, 1.0), (0.2, 1.2)]
        ):
            frames = [2, 7] if i < 4 else [4] if i == 4 else [3, 5]
            anchors.append(
                {
                    "name": f"corner-{i}",
                    "role": "fit" if i < 4 else "check",
                    "lidar_xyz": [x, 2.0, z],
                    "method": "triangulate" if i == 5 else "depth",
                    "views": [
                        [f, (32 + 20 * (x - direction * (f - 1) * 0.1)) / 64, (24 + 20 * (1 - z)) / 48]
                        for f in frames
                    ],
                }
            )
        write_json(job / "job.json", {"site": name, "title": name, "map_id": "wall"})
        write_json(
            job / "alignment.json",
            {
                "first": 2,
                "last": 7,
                "frames": "frames",
                "map2": "map2",
                "lidar": "../wall.npy",
                "anchors": anchors,
            },
        )
        fit_job(job, root / name)
        entries.append(
            {
                "site": f"{name}/site.json",
                "alignment": f"job-{name}/alignment.json",
                "exclude": [5],
                "knots": [[1, 0, -0.02, 0, 1.01]],
            }
        )
    write_json(root / "clips.json", {"clips": entries})
    return root / "clips.json"


class ApplyTest(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.config = fitted_wall(self.root)
        self.job = prepare.prepare(self.config)
        self.out = self.root / "refined"
        self.solution = self.root / "solved.npz"

    def save(self, **changes):
        # Freeze a known non-unit correction so a double application is observable.
        result = solve.refine(**self.job, levels=())
        result.update(changes)
        np.savez(self.solution, **result)

    def test_apply_once_and_merge(self):
        self.assertEqual(self.job["fit_frames"].tolist(), [True, False, False, False, False, True] * 2)
        self.save()
        sentinel = self.root / "a/review/objects.json"
        write_json(sentinel, ["old"])
        with patch(
            "sys.argv", ["apply", str(self.config), str(self.solution), "--out", str(self.out)]
        ):
            apply.main()
        self.assertEqual(read_json(sentinel), ["old"])
        self.assertEqual(len(read_json(self.out / "clips.json")["clips"]), 2)
        site = self.out / "clip-001/site.json"
        ds = Dataset(site)
        self.assertTrue(ds.ok.all())  # Exclusion from direct fitting is not exclusion from painting.
        self.assertFalse(ds.out.exists())
        np.testing.assert_allclose(ds.depth, 2.02)
        np.testing.assert_allclose(np.load(self.root / "a/depth.npy"), 2)
        with np.load(ds.path("poses")) as camera:
            np.testing.assert_array_equal(camera["source_frames"], np.arange(2, 8))
            np.testing.assert_allclose(camera["applied_depth_scale"], 1.01)
        scene = site_points(site, 10, 4)
        self.assertAlmostEqual(scene["stats"]["scale_m_per_unit"], 2.0)
        self.assertGreater(scene["stats"]["check_max_cm"], 1.9)
        report = merge_sites(self.out / "clips.json", self.root / "merged")
        self.assertGreater(report["colored_points"], 0)
        self.assertTrue(all(r["retained_points"] for r in report["clips"]))
        with self.assertRaisesRegex(ValueError, "重复修正"):
            prepare.prepare(self.out / "clips.json")
        with self.assertRaisesRegex(ValueError, "重复修正"):
            apply.apply(self.out / "clips.json", self.solution, self.root / "again")

    def test_landmark_failure_and_local_support(self):
        self.job["initial"][2, 0] = 0.3  # Check on source frame 4 slides parallel to the plane.
        self.job["initial"][6 + 4, 1] = 0.3  # Source frame 6 has no anchors and loses lidar support.
        self.save()
        reports = apply.apply(self.config, self.solution, self.out)
        self.assertEqual([r["eligible_count"] for r in reports], [0, 5])
        self.assertGreater(reports[0]["check_max_m"], 0.29)
        self.assertEqual(
            read_json(self.out / "clips.json"), {"clips": [{"site": "clip-002/site.json"}]}
        )
        with (self.out / "clip-002/frames.csv").open() as f:
            bad = list(csv.DictReader(f))[4]
        self.assertEqual(bad["source_frame"], "6")
        self.assertEqual(bad["support_10"], "0")
        self.assertIn("雷达重叠不足", bad["reason"])

    def test_three_view_median_in_original_visual_axes(self):
        # Rotate the visual frame 45 degrees about Y, leaving the measured wall fixed.
        job = self.root / "job-a"
        batch = job / "map2/000000_000007.npz"
        with np.load(batch) as data:
            fields = dict(data)
        c = np.sqrt(0.5)
        rotation = np.array([[c, 0, -c], [0, 1, 0], [c, 0, c]])
        poses = fields["poses_c2w"]
        poses[:, :3, :] = rotation.T @ poses[:, :3, :]
        np.savez(batch, **fields)
        alignment = read_json(job / "alignment.json")
        # The three observations have a median at the target along lidar axes.
        # The original visual axes give a point about 4 mm away.
        alignment["anchors"][4]["views"] = [
            [f, (32 + 20 * (dx - (f - 1) * 0.1)) / 64, (24 - 20 * dz) / 48]
            for f, dx, dz in [(3, 0.006, 0), (4, 0, 0.006), (5, -0.006, -0.006)]
        ]
        write_json(job / "alignment.json", alignment)
        first = fit_job(job, self.root / "rotated")
        np.testing.assert_allclose(first["rotation"], rotation, atol=1e-12)
        self.assertGreater(first["anchors"][4]["error_m"], 0.004)
        cfg = read_json(self.config)
        cfg["clips"][0].update(site="rotated/site.json", knots=[[1, 0.007, 0, 0, 1]])
        write_json(self.config, cfg)
        self.job = prepare.prepare(self.config)
        self.save()
        apply.apply(self.config, self.solution, self.out)
        corrected = read_json(self.out / "clip-001/quality.json")
        expected = np.array(first["anchors"][4]["predicted_m"]) + [0.007, 0, 0]
        np.testing.assert_allclose(corrected["anchors"][4]["predicted_m"], expected, atol=1e-8, rtol=0)

    def test_fit_failure_no_publish(self):
        self.job["initial"][:, 0] = 0.3
        self.save()
        with (
            patch("sys.argv", ["apply", str(self.config), str(self.solution), "--out", str(self.out)]),
            self.assertRaises(SystemExit) as exc,
        ):
            apply.main()
        self.assertEqual(exc.exception.code, 3)
        self.assertFalse(read_json(self.out / "clips.json")["clips"])
        self.assertIn(
            "原配准内点复测未通过", read_json(self.out / "report.json")["clips"][0]["warnings"]
        )

    def test_reordered_clips_and_stale_observations(self):
        self.save()
        cfg = read_json(self.config)
        write_json(self.config, {"clips": cfg["clips"][::-1]})
        with self.assertRaisesRegex(ValueError, "顺序"):
            apply.apply(self.config, self.solution, self.out)
        write_json(self.config, cfg)
        last = self.root / "job-b/alignment.json"
        original = read_json(last)
        original["anchors"][0]["views"][0][1] += 0.05
        write_json(last, original)
        with self.assertRaisesRegex(ValueError, "观测"):
            apply.apply(self.config, self.solution, self.out)
        self.assertFalse(self.out.exists())

    def test_original_solver_interface(self):
        self.job.pop("clip_records")
        self.save()
        with self.assertRaisesRegex(ValueError, "片段记录"):
            apply.apply(self.config, self.solution, self.out)

    def test_solved_cameras_and_prior_rejection(self):
        # A rejected frame must stay rejected even when it has perfect support after refinement.
        filename = self.root / "a/poses.npz"
        with np.load(filename) as src:
            cameras = dict(src)
        cameras["paint_eligible"][4] = False
        np.savez(filename, **cameras)
        result = solve.refine(**prepare.prepare(self.config))
        np.savez(self.solution, **result)
        reports = apply.apply(self.config, self.solution, self.out)
        self.assertEqual([r["eligible_count"] for r in reports], [5, 6])
        self.assertFalse(Dataset(self.out / "clip-001/site.json").ok[4])
        result["poses_c2w"][1, 0, 3] += 0.3
        np.savez(self.solution, **result)
        with self.assertRaisesRegex(ValueError, "初始相机"):
            apply.apply(self.config, self.solution, self.root / "mismatch")


if __name__ == "__main__":
    unittest.main()
