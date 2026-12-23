"""Numerical and public file checks. No images or weights outside the repository."""

import json
import unittest
from unittest.mock import patch

import numpy as np
from scipy.spatial.transform import Rotation

if __package__:
    from . import public_points as demo
else:
    import public_points as demo


class AlignmentTests(unittest.TestCase):
    def test_known_tilt_and_collinear_footpoints(self):
        # These three points alone leave rotation about the row unconstrained.
        target = np.array([[0.2, 1, 0], [0.2, 2, 0], [0.2, 4, 0]])
        floor = np.array([[0, 0, 0], [0, 2, 0], [3, 0, 0], [3, 2, 0]])
        R = Rotation.from_euler("xyz", [0.2, -0.3, 1.1]).as_matrix()
        t = np.array([0.2, -1.3, 0.7])

        def to_camera(points):
            return (points - t) @ R / 3.75

        a = demo.floor_frame(to_camera(floor), [0, 1, 2, 3], 0.02)
        b = demo.floor_frame(floor, [0, 1, 2, 3], 0.02)
        scale, rot, shift = demo.floor_similarity(to_camera(target), target, a, b)
        self.assertAlmostEqual(scale, 3.75)
        np.testing.assert_allclose(rot, R, atol=1e-10)
        np.testing.assert_allclose(shift, t, atol=1e-10)

    def test_public_preview(self):
        data = demo.load()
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
        # Regression values for these two specific public previews, not acceptance limits.
        self.assertAlmostEqual(stats["scale_m_per_unit"], 6.0434, places=4)
        self.assertAlmostEqual(stats["fit_rmse_cm"], 1.65, places=2)
        self.assertAlmostEqual(stats["check_rmse_cm"], 8.54, places=2)
        self.assertAlmostEqual(stats["check_max_cm"], 14.49, places=2)
        check = [r for r in data["anchors"] if r["role"] == "check"]
        err = [100 * np.linalg.norm(np.subtract(r["visual"], r["lidar"])) for r in check]
        self.assertAlmostEqual(np.sqrt(np.mean(np.square(err))), stats["check_rmse_cm"])

        # Swapping a check point changes its residual, never the fit or camera track.
        marks = demo.LANDMARKS.copy()
        name, role, _, seed = marks[-1]
        marks[-1] = (name, role, marks[-2][2], seed)
        with patch.object(demo, "LANDMARKS", marks):
            altered = demo.load()
        self.assertGreater(altered["stats"]["check_max_cm"], 100)
        np.testing.assert_array_equal(altered["trajectory"], data["trajectory"])
        np.testing.assert_array_equal(altered["visual"], data["visual"])


if __name__ == "__main__":
    unittest.main()
