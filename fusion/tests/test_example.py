"""Numerical and public file checks. No images or weights outside the repository."""

import csv
import json
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from scipy.spatial.transform import Rotation

from alignment.floor import floor_frame, floor_similarity
from example import INPUTS, export, load_example


class AlignmentTests(unittest.TestCase):
    def test_known_tilt_and_collinear_footpoints(self):
        # These three points alone leave rotation about the row unconstrained.
        target = np.array([[0.2, 1, 0], [0.2, 2, 0], [0.2, 4, 0]])
        floor = np.array([[0, 0, 0], [0, 2, 0], [3, 0, 0], [3, 2, 0]])
        R = Rotation.from_euler("xyz", [0.2, -0.3, 1.1]).as_matrix()
        t = np.array([0.2, -1.3, 0.7])

        def to_camera(points):
            return (points - t) @ R / 3.75

        a = floor_frame(to_camera(floor), [0, 1, 2, 3], 0.02)
        b = floor_frame(floor, [0, 1, 2, 3], 0.02)
        scale, rot, shift = floor_similarity(to_camera(target), target, a, b)
        self.assertAlmostEqual(scale, 3.75)
        np.testing.assert_allclose(rot, R, atol=1e-10)
        np.testing.assert_allclose(shift, t, atol=1e-10)

    def test_office_arrays(self):
        data, matrix = load_example()
        stats = data["stats"]
        self.assertEqual(data["lidar"].shape, (339454, 3))
        self.assertEqual(data["visual"].shape, (145000, 3))
        self.assertEqual(data["rgb"].shape, data["visual"].shape)
        self.assertEqual(data["rgb"].dtype, np.uint8)
        self.assertEqual(data["trajectory"].shape, (68, 3))
        self.assertEqual(data["forward"].shape, (68, 3))
        np.testing.assert_allclose(np.linalg.norm(data["forward"], axis=1), 1.0)
        json.dumps([stats, data["anchors"]], allow_nan=False)
        self.assertEqual(stats["fit_count"], 3)
        self.assertEqual(stats["check_count"], 3)
        # Regression values for the published numeric inputs, not acceptance limits.
        self.assertAlmostEqual(stats["scale_m_per_unit"], 6.0434, places=4)
        self.assertAlmostEqual(stats["fit_rmse_cm"], 1.65, places=2)
        self.assertAlmostEqual(stats["check_rmse_cm"], 8.54, places=2)
        self.assertAlmostEqual(stats["check_max_cm"], 14.49, places=2)
        check = [r for r in data["anchors"] if r["role"] == "check"]
        err = [100 * np.linalg.norm(np.subtract(r["visual"], r["lidar"])) for r in check]
        self.assertAlmostEqual(np.sqrt(np.mean(np.square(err))), stats["check_rmse_cm"])

        # Swapping a check point changes its residual, never the fit or camera track.
        cfg = json.loads((INPUTS / "landmarks.json").read_text(encoding="utf-8"))
        rows = cfg["landmarks"]
        rows[-1]["visual_index"] = rows[-2]["visual_index"]
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / "wrong.json"
            path.write_text(json.dumps(cfg), encoding="utf-8")
            altered, same = load_example(landmarks=path)
        np.testing.assert_array_equal(matrix, same)
        self.assertGreater(altered["stats"]["check_max_cm"], 100)
        np.testing.assert_array_equal(altered["trajectory"], data["trajectory"])
        np.testing.assert_array_equal(altered["visual"], data["visual"])

    def test_numeric_outputs_reconstruct_the_same_cloud(self):
        scene, matrix = load_example()
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            export(scene, matrix, root)
            report = json.loads((root / "transform.json").read_text(encoding="utf-8"))
            transform = np.asarray(report["matrix_4x4"])
            with np.load(INPUTS / "office.npz") as src, np.load(root / "clouds.npz") as saved:
                visual = src["visual_xyz"] @ transform[:3, :3].T + transform[:3, 3]
                np.testing.assert_allclose(saved["visual_xyz_m"], visual, atol=1e-12)
                np.testing.assert_array_equal(saved["lidar_xyz_m"], src["lidar_xyz_mm"] / 1000.0)
                np.testing.assert_array_equal(saved["visual_rgb"], src["visual_rgb"])
                header, payload = (root / "visual_in_lidar.ply").read_bytes().split(b"end_header\n", 1)
                self.assertIn(b"element vertex 145000\n", header)
                cloud = np.frombuffer(payload, dtype=[("xyz", "<f4", 3), ("rgb", "u1", 3)])
                np.testing.assert_allclose(cloud["xyz"], visual, atol=1e-6)
                np.testing.assert_array_equal(cloud["rgb"], src["visual_rgb"])
            with (root / "residuals.csv").open(encoding="utf-8") as f:
                rows = list(csv.DictReader(f))
            errors = [float(r["error_cm"]) for r in rows if r["role"] == "check"]
            self.assertEqual(len(rows), 6)
            self.assertEqual(len(errors), 3)
            self.assertAlmostEqual(np.sqrt(np.mean(np.square(errors))), report["stats"]["check_rmse_cm"])
            self.assertEqual(len(list(root.glob("*.html"))), 0)


if __name__ == "__main__":
    unittest.main()
