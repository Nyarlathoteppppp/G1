"""A fresh map must work without private office paths, camera poses or calibration values."""

import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

import numpy as np
from PIL import Image
from plyfile import PlyData

import fieldkit
from demo.surveys import generate
from sitefusion.catalog import write_json
from sitefusion.data import read_json
from sitefusion.merge import add_layer, merge_sites, vertices


class FieldkitTest(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name) / "不同场地 with spaces"
        generate(self.root)
        self.wall, self.corner = self.root / "wall", self.root / "corner"

    def run_site(self, base):
        fieldkit.init(base / "project.json", base / "jobs")
        return fieldkit.fuse(base / "jobs", base / "result")

    def test_independent_sensor_frames_and_layouts(self):
        for base, scales in [(self.wall, [2.0]), (self.corner, [1.25, 3.0])]:
            result = self.run_site(base)
            self.assertEqual(result["map_id"], base.name)
            out = base / "result"
            merged = out / "merged"
            v = PlyData.read(str(merged / "fused.ply"))["vertex"].data
            if base == self.corner:
                ref = PlyData.read(str(base / "mobile.ply"))["vertex"].data
                for key in ("x", "y", "z", "intensity"):
                    np.testing.assert_array_equal(v[key], ref[key])
            else:
                xyz = np.load(base / "mobile.npy")
                np.testing.assert_array_equal(np.stack([v[k] for k in "xyz"], axis=1), xyz)
                self.assertNotIn("intensity", v.dtype.names)
            self.assertEqual(len(v), result["lidar_points"])
            painted = v["has_rgb"] == 1
            self.assertEqual(int(painted.sum()), result["colored_points"])
            self.assertTrue(np.any(~painted))
            self.assertTrue(np.all(v["clip_id"][~painted] == 0))
            for channel in ("red", "green", "blue"):
                self.assertTrue(np.all(v[channel][~painted] == 144))
            for i, scale in enumerate(scales, 1):
                path = out / f"clip-{i:03d}"
                quality = read_json(path / "quality.json")
                self.assertAlmostEqual(quality["scale_m_per_unit"], scale, places=5)
                self.assertLess(quality["check_max_m"], 1e-5)
                with np.load(path / "poses.npz") as poses:
                    np.testing.assert_array_equal(poses["source_frames"], np.arange(2, 7))
                which = v["clip_id"] == i
                self.assertTrue(which.any())
                self.assertEqual(int(which.sum()), result["clips"][i - 1]["retained_points"])
                if base == self.corner:
                    # The two views describe different walls. A reused transform assigns the wrong colour.
                    if i == 1:
                        np.testing.assert_allclose(v["x"][which], 10)
                        self.assertGreater(np.median(v["red"][which]), 210)
                    else:
                        np.testing.assert_allclose(v["y"][which], -2)
                        self.assertLess(np.median(v["red"][which]), 100)
                selected = v[which]
                self.assertTrue(np.all(np.abs(selected["image_id"] - selected["witness_frame"]) >= 2))
                with np.load(merged / f"clip-{i:03d}/photo_source.npz") as layer:
                    np.testing.assert_array_equal(np.flatnonzero(which), layer["lidar_row"])
                    np.testing.assert_array_equal(selected["red"], layer["rgb"][:, 0])
                    np.testing.assert_array_equal(selected["u"], layer["uv"][:, 0])
                    np.testing.assert_array_equal(selected["image_id"], layer["image_id"])

    def test_unusable_fit_and_bad_check_are_distinct(self):
        project = self.corner / "project.json"
        spec = read_json(project)
        spec["clips"][0]["anchors"][-1]["lidar_xyz"][0] += 1
        write_json(project, spec)
        result = self.run_site(self.corner)
        reports = read_json(self.corner / "result/report.json")["clips"]
        self.assertEqual([r["eligible_frames"] for r in reports], [0, 5])
        self.assertGreater(reports[0]["check_rmse_m"], 0.5)
        self.assertEqual([c["site"] for c in result["clips"]], ["clip2"])
        pointer = result["clips"][0]["config"]
        self.assertTrue(
            (self.corner / "result/merged" / pointer).samefile(
                self.corner / "result/clip-002/site.json"
            )
        )
        # Fewer than three control points in the first clip cannot block the second.
        first = self.corner / "jobs/clip-001/alignment.json"
        cfg = read_json(first)
        cfg["anchors"] = cfg["anchors"][2:]
        write_json(first, cfg)
        partial = self.corner / "partial"
        result = fieldkit.fuse(self.corner / "jobs", partial)
        self.assertEqual([c["site"] for c in result["clips"]], ["clip2"])
        self.assertIn("fit", read_json(partial / "report.json")["clips"][0]["error"])

    def test_no_usable_clip_does_not_publish_a_map(self):
        project = self.wall / "project.json"
        spec = read_json(project)
        spec["clips"][0]["anchors"][-1]["lidar_xyz"][2] += 1
        write_json(project, spec)
        jobs, out = self.wall / "jobs", self.wall / "result"
        fieldkit.init(project, jobs)
        with patch("sys.argv", ["site", "fuse", str(jobs), "--out", str(out)]):
            with self.assertRaises(SystemExit) as exit_status:
                fieldkit.main()
        self.assertEqual(exit_status.exception.code, 3)
        self.assertFalse((out / "merged").exists())
        self.assertEqual(read_json(out / "clips.json")["clips"], [])
        self.assertFalse(read_json(out / "clip-001/quality.json")["checks_passed"])

    def test_inputs_use_prediction_manifest_and_one_based_source_images(self):
        spec = read_json(self.wall / "project.json")
        spec["clips"][0].pop("anchors")
        spec["clips"][0].pop("first")
        write_json(self.wall / "project.json", spec)
        model = self.wall / "clip1/map2"
        npz = next(model.glob("*.npz"))
        npz.rename(model / "part.npz")
        write_json(model / "manifest.json", dict(completed_outputs=["part.npz"], pose_convention="C2W"))
        jobs = self.wall / "jobs"
        fieldkit.init(self.wall / "project.json", jobs)
        cfg = read_json(jobs / "clip-001/alignment.json")
        self.assertEqual((cfg["first"], cfg["last"], cfg["anchors"]), (1, 6, []))
        with self.assertRaisesRegex(ValueError, "picker"):
            fieldkit.fuse(jobs, self.wall / "result")
        self.assertFalse((self.wall / "result").exists())
        with self.assertRaises(FileExistsError):
            fieldkit.init(self.wall / "project.json", jobs)
        (self.wall / "clip1/frames/0003.jpg").unlink()
        with self.assertRaisesRegex(ValueError, "0003.jpg"):
            fieldkit.init(self.wall / "project.json", self.wall / "new")

    def test_same_number_of_lidar_rows_is_insufficient(self):
        self.run_site(self.corner)
        out = self.corner / "result"
        cfg = out / "clip-002/site.json"
        second = read_json(cfg)
        second["map_id"] = "other-map"
        write_json(cfg, second)
        with self.assertRaisesRegex(ValueError, "map_id"):
            merge_sites(out / "clips.json", out / "invalid")
        second["map_id"] = "corner"
        original = np.load(self.corner / "jobs/lidar.npy")
        second["lidar"] = "copy.npy"
        write_json(cfg, second)
        np.save(cfg.parent / "copy.npy", original[::-1])
        with self.assertRaisesRegex(ValueError, "行序"):
            merge_sites(out / "clips.json", out / "invalid")
        self.assertFalse((out / "invalid").exists())
        np.save(cfg.parent / "copy.npy", original)
        joined = merge_sites(out / "clips.json", out / "again")
        self.assertEqual(
            joined["colored_points"], read_json(out / "merged/fusion.json")["colored_points"]
        )
        second["site"] = "clip1"
        write_json(cfg, second)
        with self.assertRaisesRegex(ValueError, "site 重复"):
            merge_sites(out / "clips.json", out / "invalid")

    def test_lidar_support_must_correspond_to_the_same_map(self):
        project = self.wall / "project.json"
        write_json(project, dict(read_json(project), support="support.npy"))
        np.save(self.wall / "support.npy", np.ones((3, 4), dtype="i4"))
        with self.assertRaisesRegex(ValueError, "support.npy"):
            fieldkit.init(project, self.wall / "jobs")

        self.assertFalse((self.wall / "jobs").exists())

    def test_registered_job_can_be_used_without_a_manifest(self):
        fieldkit.init(self.wall / "project.json", self.wall / "jobs")
        job = self.wall / "jobs/clip-001"
        # A single job has the same contract as pipeline.py prepare + infer.
        out = self.wall / "direct"
        self.assertGreater(fieldkit.fuse(job, out)["colored_points"], 0)
        self.assertTrue((out / "merged/fused.ply").is_file())
        with self.assertRaises(FileExistsError):
            fieldkit.fuse(job, out)

    def test_good_geometry_alone_cannot_supply_a_photo_witness(self):
        for i in range(6):
            Image.new("RGB", (64, 48), (i * 50, 0, 0)).save(self.wall / f"clip1/frames/{i + 1:04d}.jpg")
        result = self.run_site(self.wall)
        self.assertEqual(result["clips"][0]["eligible_frames"], 5)
        self.assertEqual(result["colored_points"], 0)
        self.assertTrue((self.wall / "result/merged/fusion.json").is_file())
        self.assertFalse((self.wall / "result/merged/fused.ply").exists())

    def test_overlapping_points_choose_the_smaller_gap_and_keep_ties(self):
        v = vertices(np.zeros((3, 3), dtype="f4"))
        best = np.full(3, np.inf)
        for i, gaps in [(1, [0.02, 0.03]), (2, [0.02, 0.01])]:
            layer = dict(
                lidar_row=np.array([1, 2]),
                gap_m=np.array(gaps),
                image_id=np.full(2, i),
                witness_frame=np.full(2, i + 2),
                rgb=np.full((2, 3), 10 * i),
                uv=np.full((2, 2), 20 * i),
            )
            add_layer(v, best, layer, i)
        np.testing.assert_array_equal(v["clip_id"], [0, 1, 2])
        np.testing.assert_array_equal(v["red"], [144, 10, 20])
        np.testing.assert_array_equal(v["v"], [0, 20, 40])
        np.testing.assert_array_equal(v["witness_frame"], [0, 3, 4])
