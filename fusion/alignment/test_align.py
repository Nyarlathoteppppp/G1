"""Synthetic checks use only a generated plane and deliberately bad correspondences."""

from pathlib import Path
from tempfile import TemporaryDirectory
import json
import unittest

import numpy as np
from PIL import Image
from scipy.spatial.transform import Rotation

from alignment import align


class GeometryTest(unittest.TestCase):
    def setUp(self):
        rng = np.random.default_rng(76)
        self.source = rng.normal(size=(11, 3))
        self.T = align.Similarity(
            3.7, Rotation.from_rotvec([0.43, -0.3, 1.8]).as_matrix(), np.array([-5.0, 12.0, 3.2])
        )
        self.target = self.T.apply(self.source)

    def test_outliers(self):
        self.target[1:4] += [1.0, 2.0, 3.0]
        T, ok = align.robust(self.source, self.target, 0.10)
        np.testing.assert_array_equal(np.flatnonzero(~ok), [1, 2, 3])
        self.assertAlmostEqual(np.linalg.det(T.R), 1)
        np.testing.assert_allclose(T.apply(self.source), self.T.apply(self.source), atol=1e-10)

    def test_collinear(self):
        p = np.arange(15).reshape(-1, 3)
        with self.assertRaisesRegex(ValueError, "退化"):
            align.robust(p, self.T.apply(p), 0.1)

    def test_inconsistent(self):
        with self.assertRaisesRegex(ValueError, "失配"):
            align.robust(self.source, self.target[::-1], 0.01)


class ClipTest(unittest.TestCase):
    def setUp(self):
        # Three frames of a vertical wall. The original source starts at frame 2.
        P = np.repeat(np.eye(4)[None], 3, axis=0)
        P[:, 0, 3] = [-0.1, 0, 0.1]
        K = np.repeat(np.array([[[100.0, 0.0, 80.0], [0.0, 100.0, 60.0], [0.0, 0.0, 1.0]]]), 3, axis=0)
        z = np.ones((3, 120, 160), "f4")
        self.clip = align.Clip(2, P, K, z, 5 * z)
        self.T = align.Similarity(
            3.0, np.array([[1.0, 0, 0], [0, 0, 1], [0, -1, 0]]), np.array([6.0, 2.0, 0.7])
        )
        self.anchors = []
        for i, (a, b) in enumerate([(-0.4, 0.3), (0.4, 0.3), (0.4, -0.3), (-0.4, -0.3), (0, 0.1)]):
            self.anchors.append(
                dict(
                    name=str(i),
                    role="check" if i == 4 else "fit",
                    lidar_xyz=self.T.apply(np.array([a, b, 1.0])).tolist(),
                    views=[
                        [j + 2, (80 + (a - p[0, 3]) * 100) / 160, (60 + b * 100) / 120]
                        for j, p in enumerate(P)
                        if j != 1
                    ],
                )
            )
        self.anchors[1]["method"] = "triangulate"
        u, v = np.meshgrid(np.arange(-0.9, 0.91, 0.01), np.arange(-0.6, 0.61, 0.01))
        self.map = self.T.apply(np.c_[u.ravel(), v.ravel(), np.ones(u.size)])

    def test_wrong_check_does_not_move_fit(self):
        self.anchors[-1]["lidar_xyz"][0] += 0.5
        T, ok, q, _ = align.fit_clip(self.clip, self.anchors, self.map, {})
        self.assertFalse(ok.any())
        self.assertAlmostEqual(q["check_max_m"], 0.5)
        self.assertFalse(q["checks_passed"])
        np.testing.assert_allclose(T.t, self.T.t)

    def test_no_overlap(self):
        _, ok, q, _ = align.fit_clip(self.clip, self.anchors, self.map + 200, {"surface": True})
        self.assertEqual(q["status"], "review")
        self.assertFalse(ok.any())
        self.assertEqual(q["surface"]["iterations"], 0)

    def test_surface_withheld_and_valid(self):
        T, ok, q, _ = align.fit_clip(self.clip, self.anchors, self.map, {"surface": True})
        self.assertTrue(ok.all())
        self.assertGreater(q["surface"]["iterations"], 0)
        self.assertEqual(q["surface"]["withheld_frames"], [2, 4])
        self.assertAlmostEqual(T.scale, self.T.scale)

    def test_extrapolation_rejected(self):
        for a in self.anchors:
            a["views"] = a["views"][:1]
            a["method"] = "depth"
        _, ok, _, _ = align.fit_clip(self.clip, self.anchors, self.map, {})
        np.testing.assert_array_equal(ok, [True, False, False])

    def test_minimum_parallax(self):
        self.anchors[1]["views"] = self.anchors[1]["views"][:1]
        with self.assertRaisesRegex(ValueError, "视差"):
            self.clip.landmark(self.anchors[1])

    def test_missing_holdout(self):
        with self.assertRaisesRegex(ValueError, "独立"):
            align.fit_clip(self.clip, self.anchors[:-1], self.map, {})

    def test_repeated_holdout(self):
        self.anchors[-1]["lidar_xyz"] = self.anchors[0]["lidar_xyz"]
        with self.assertRaisesRegex(ValueError, "重复"):
            align.fit_clip(self.clip, self.anchors, self.map, {})

    def test_export_end_to_end(self):
        with TemporaryDirectory() as tmp:
            path = Path(tmp)
            np.save(path / "map.npy", np.c_[self.map, np.ones(len(self.map))])
            cfg = dict(map2=".", lidar="map.npy", frames=".", first=2, last=4, anchors=self.anchors)
            (path / "config.json").write_text(json.dumps(cfg))
            for ix in ([2], [0, 1]):
                np.savez(
                    path / f"{ix[0]:06d}_{ix[-1] + 1:06d}.npz",
                    raw_indices=np.array(ix) + 1,
                    poses_c2w=self.clip.P[ix],
                    intrinsics=self.clip.K[ix],
                    depth=self.clip.Z[ix, :, :, None],
                    depth_conf=self.clip.C[ix],
                )
            for j in range(2, 5):
                Image.new("RGB", (320, 240), (j * 30,) * 3).save(path / f"{j:04d}.jpg")
            with self.assertRaisesRegex(ValueError, "缺少"):
                align.read_clip(path, 1, 4)
            out = path / "export"
            q = align.run(path / "config.json", out)
            self.assertEqual(q["status"], "ok")
            with np.load(out / "poses.npz") as data:
                np.testing.assert_array_equal(data["source_frames"], [2, 3, 4])
                np.testing.assert_array_equal(data["paint_eligible"], [True] * 3)
                np.testing.assert_allclose(data["intrinsics"], self.clip.K)
                np.testing.assert_allclose(data["poses_c2w"], self.T.poses(self.clip.P), atol=1e-10)
            np.testing.assert_allclose(np.load(out / "depth.npy"), self.clip.Z * 3)
            np.testing.assert_allclose(np.load(out / "confidence.npy"), self.clip.C)
            with Image.open(out / "frames/0001.jpg") as im:
                self.assertEqual(im.size, (160, 120))
                self.assertEqual(im.getpixel((0, 0)), (60, 60, 60))


if __name__ == "__main__":
    unittest.main()
