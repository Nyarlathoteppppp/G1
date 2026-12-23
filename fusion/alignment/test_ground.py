"""A line of ground contacts can constrain a map only when the floor is observed."""

from copy import deepcopy
import unittest

import numpy as np
from scipy.spatial import cKDTree

from alignment.align import Clip, fit_clip
from alignment.floor import camera_floor
from multiclip.apply import recheck


class GroundContactsTest(unittest.TestCase):
    def setUp(self):
        # A level camera 0.90 m above the floor faces a wall at 2.40 m.
        # The horizon is y=60, the floor starts at y=90, and 1 visual unit = 1.50 m.
        frames = 5
        p = np.tile(np.eye(4), (frames, 1, 1))
        p[:, 0, 3] = np.arange(frames) * 0.03 / 1.5
        k = np.tile([[80, 0, 80], [0, 80, 60], [0, 0, 1]], (frames, 1, 1))
        y = np.indices((120, 160))[0]
        depth = 0.90 * 80 / np.maximum(y - 60, 30)
        z = np.tile(depth / 1.5, (frames, 1, 1))
        self.clip = Clip(1, p, k, z, np.ones_like(z) * 5)
        self.cfg = {"floor_z_m": -0.15}
        self.anchors = [
            dict(
                name=f"contact-{i}",
                role="fit" if i < 3 else "check",
                lidar_xyz=[3 + x, -2.6, -0.15],
                views=[[f, (80 + (x - 0.03 * (f - 1)) * 80 / 2.4) / 160, 90 / 120] for f in (1, 3, 5)],
            )
            for i, x in enumerate([-1.0, 0.0, 1.0, 0.52])
        ]
        x, z = np.mgrid[-3:3:0.05, 0:3:0.05].reshape(2, -1)
        self.scan = np.column_stack([x + 3, np.full(len(x), -2.6), z - 0.15])

    def test_floor_supports_collinear_contacts_except_in_free_3d_fit(self):
        with self.assertRaisesRegex(ValueError, "退化"):
            fit_clip(self.clip, self.anchors, self.scan, {})
        t, eligible, quality, _ = fit_clip(self.clip, self.anchors, self.scan, self.cfg)
        self.assertTrue(eligible.all())
        self.assertAlmostEqual(t.scale, 1.5)
        np.testing.assert_allclose(t.t, [3, -5, 0.75], atol=1e-6)
        self.assertLess(quality["check_rmse_m"], 1e-6)
        self.assertTrue(all(a["method"] == "floor" for a in quality["anchors"]))
        metric = Clip(1, t.poses(self.clip.P), self.clip.K, self.clip.Z * t.scale, self.clip.C)
        report, _ = recheck(metric, self.anchors, quality, cKDTree(self.scan), metric, [""] * 5)
        self.assertTrue(report["checks_passed"])
        outlier = deepcopy(self.anchors)
        outlier[-1]["lidar_xyz"][0] += 0.3
        alt, ok, stats, _ = fit_clip(self.clip, outlier, self.scan, self.cfg)
        np.testing.assert_allclose(t.R, alt.R)
        self.assertFalse(ok.any())
        self.assertAlmostEqual(stats["check_max_m"], 0.3)

    def test_incompatible_data_does_not_imply_ground(self):
        with self.assertRaisesRegex(ValueError, "surface"):
            fit_clip(self.clip, self.anchors, self.scan, dict(self.cfg, surface=True))
        self.anchors[2]["lidar_xyz"][2] = 0.90
        with self.assertRaisesRegex(ValueError, "floor_z_m"):
            fit_clip(self.clip, self.anchors, self.scan, self.cfg)
        with self.assertRaisesRegex(ValueError, "没有朝向"):
            self.clip.landmark({"views": [[1, 0.35, 0.2]], "name": "above"}, camera_floor(self.clip)[0])
        self.clip.Z.fill(0)
        with self.assertRaisesRegex(ValueError, "地面"):
            camera_floor(self.clip)
