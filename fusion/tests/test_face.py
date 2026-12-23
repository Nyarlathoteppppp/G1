"""Vertical planar comparison on independent synthetic pinhole clips."""

import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from scipy.spatial.transform import Rotation

from crosscheck import on_face, run_pair

if __package__:
    from .test_workbench import CENTRES, TARGET, WALL, K, R, make_site, save
else:
    from test_workbench import CENTRES, TARGET, WALL, K, R, make_site, save


def project(points, camera, rotation=R):
    xyz = (np.asarray(points) - camera) @ rotation
    pixels = xyz @ K.T
    return pixels[:, :2] / pixels[:, 2:]


class FaceGeometryTest(unittest.TestCase):
    def test_known_plane_and_independent_third_point(self):
        controls = WALL[1:3]
        uv = [[24, 20], [40, 20], [32, 24]]
        pos, incidence = on_face(K, R, controls, uv)
        np.testing.assert_allclose(pos, TARGET, atol=1e-12)
        self.assertAlmostEqual(incidence, 1.0)
        # Moving only the test pixel cannot change the two reference corners.
        moved, _ = on_face(K, R, controls, [*uv[:2], [34, 28]])
        np.testing.assert_allclose(moved, [0.125, 2.0, 0.75], atol=1e-12)

    def test_oblique_view_and_rotated_vertical_wall(self):
        edge = np.array([0.8, 0.6, 0.0])
        left = np.array([-0.4, 2.0, 1.25])
        right = left + edge
        target = left + 0.37 * edge - [0.0, 0.0, 0.42]
        camera = np.array([0.12, -0.2, 0.95])
        rotation = Rotation.from_euler("xyz", [7, -8, 12], degrees=True).as_matrix() @ R
        uv = project([left, right, target], camera, rotation)
        self.assertTrue(np.all((uv > 0) & (uv < [64, 48])))
        actual, incidence = on_face(K, rotation, [left, right], uv)
        np.testing.assert_allclose(actual, target, atol=1e-12)
        ray = target - camera
        expected = abs(ray @ [0.6, -0.8, 0.0]) / np.linalg.norm(ray)
        self.assertAlmostEqual(incidence, expected)

    def test_degenerate_geometry_is_not_reported(self):
        a, b = WALL[1:3]
        uv = [[24, 20], [40, 20], [32, 24]]
        cases = [
            ([a, a], uv),  # coincident world corners
            ([a, [b[0], b[1], b[2] - 0.2]], uv),  # non-level edge
            ([a, b], [uv[0], uv[0], uv[2]]),  # coincident pixels
            ([[0, 1, 1], [0, 2, 1]], uv),  # centre ray parallel to plane
            ([[0, 1, 1], [0, 2, 1]], [uv[0], uv[1], [30, 24]]),  # opposite signs
        ]
        for controls, pixels in cases:
            with self.subTest(controls=controls, pixels=pixels), self.assertRaises(ValueError):
                on_face(K, R, controls, pixels)


class PairTest(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.clips = []
        for site, centres in (("left", CENTRES), ("right", CENTRES + 0.125)):
            path = make_site(self.root / site, site=site, centres=centres)
            rows = []
            for f in (1, 2, 3, 6):
                left, right, target = project(
                    [WALL[1], WALL[2], TARGET], [centres[f - 1], 0.0, 1.0]
                ).tolist()
                # f=2 lacks one reference. f=6 is ineligible and deliberately incorrect.
                rows.append(
                    dict(
                        frame=f,
                        left=None if f == 2 else left,
                        right=right,
                        button=target if f != 6 else [1, 1],
                    )
                )
            self.clips.append(dict(config=str(path.relative_to(self.root)), observations=rows))
        self.cfg = dict(clips=self.clips, features={"button": "按钮"}, control_m=WALL[1:3])

    def run_config(self):
        return run_pair(save(self.root / "pair.json", self.cfg))

    def test_diagnostic_only_excludes_incomplete_and_ineligible_views(self):
        result = self.run_config()
        self.assertEqual(result["role"], "diagnostic_only")
        self.assertIsNone(result["navigation_goal"])
        self.assertEqual(result["map_id"], "v1")
        (feature,) = result["features"]
        for key in ("direct_difference_cm", "face_difference_cm", "snapped_difference_cm"):
            self.assertAlmostEqual(feature[key], 0.0)
        self.assertEqual([r["site"] for r in feature["clips"]], ["left", "right"])
        for entry in feature["clips"]:
            self.assertEqual([o["frame"] for o in entry["observations"]], [1, 3])
            np.testing.assert_allclose(entry["face_median_m"], TARGET, atol=1e-12)
            self.assertAlmostEqual(entry["face_spread_max_cm"], 0.0)
            self.assertAlmostEqual(entry["nearest_lidar_cm"], 0.0)
            self.assertEqual(entry["nearest_lidar_row"], 0)
            self.assertEqual(entry["projection_fit"]["used"], 2)
        self.assertFalse(list(self.root.rglob("catalog.json")))

    def test_one_pixel_cross_clip_shift_is_reported_in_centimetres(self):
        for obs in self.clips[1]["observations"]:
            obs["button"][0] += 1.0
        (feature,) = self.run_config()["features"]
        for key in ("direct_difference_cm", "face_difference_cm", "snapped_difference_cm"):
            self.assertAlmostEqual(feature[key], 6.25)
        self.assertEqual(feature["clips"][1]["nearest_lidar_row"], 3)

    def test_distinguish_subpixel_disagreement_from_same_nearest_row(self):
        for obs in self.clips[1]["observations"]:
            obs["button"][0] += 0.25
        (feature,) = self.run_config()["features"]
        self.assertAlmostEqual(feature["face_difference_cm"], 1.5625)
        self.assertAlmostEqual(feature["snapped_difference_cm"], 0.0)
        self.assertAlmostEqual(feature["clips"][1]["nearest_lidar_cm"], 1.5625)

    def test_requires_two_complete_frames_and_real_frame_numbers(self):
        rows = self.clips[0]["observations"]
        for bad in (
            [rows[0], rows[1], rows[3]],
            [rows[0], rows[0]],
            [rows[0], dict(rows[2], frame=0)],
            [rows[0], dict(rows[2], frame=7)],
        ):
            with self.subTest(observations=bad), self.assertRaises(ValueError):
                self.clips[0]["observations"] = bad
                self.run_config()

    def test_same_capture_cannot_self_validate_as_a_pair(self):
        self.cfg["clips"] = [self.clips[0], self.clips[0]]
        with self.assertRaises(ValueError):
            self.run_config()

    def test_control_pixels_follow_the_same_bounds_as_target_pixels(self):
        row = self.clips[0]["observations"][0]
        for key, uv in (("left", [-2, 20]), ("right", [64, 20]), ("right", [40, 48])):
            old = row[key]
            with self.subTest(key=key, uv=uv), self.assertRaises(ValueError):
                row[key] = uv
                self.run_config()
            row[key] = old

    def test_pair_requires_matching_map_ids_and_two_clips(self):
        self.cfg["clips"] = self.clips[:1]
        with self.assertRaises(ValueError):
            self.run_config()
        self.cfg["clips"] = self.clips
        make_site(self.root / "right", site="right", map_id="v2", centres=CENTRES + 0.125)
        with self.assertRaises(ValueError):
            self.run_config()


if __name__ == "__main__":
    unittest.main()
