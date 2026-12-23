"""CPU-only synthetic geometry tests. No recorded images, pretrained weights or UI."""

import json
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

import numpy as np

from . import evaluate, prepare, solve


def wall_case(folder):
    """Two independent traversals of a wall at Y=2 m. Visual depth is biased by 5 cm."""
    x, z = np.mgrid[-2:2:0.025, 0:2:0.025].reshape(2, -1)
    np.save(folder / "lidar.npy", np.column_stack((x, np.full_like(x, 2), z)))
    for name, direction in (("a", 1), ("b", -1)):
        p = folder / name
        p.mkdir()
        pose = np.tile(np.eye(4), (6, 1, 1))
        pose[:, :3, :3] = [[1, 0, 0], [0, 0, 1], [0, -1, 0]]
        pose[:, 2, 3] = 1.0
        pose[:, 0, 3] = np.linspace(-0.3, 0.3, 6) * direction
        k = np.tile([[40, 0, 32], [0, 40, 24], [0, 0, 1]], (6, 1, 1))
        np.savez(p / "poses.npz", poses_c2w=pose, intrinsics=k, paint_eligible=[True] * 5 + [False])
        np.save(p / "depth.npy", np.full((6, 48, 64), 2.05, "f4"))
        # An entire region below the normal selection threshold.
        q = np.full((6, 48, 64), 5.0, "f4")
        q[:, :, :10] = 0.0
        np.save(p / "confidence.npy", q)
        cfg = dict(
            map_id="wall",
            lidar="../lidar.npy",
            depth="depth.npy",
            confidence="confidence.npy",
            poses="poses.npz",
        )
        (p / "site.json").write_text(json.dumps(cfg))
    job = dict(
        clips=[
            dict(site="a/site.json", exclude=[3], anchors=[[1, -0.4, 2.0, 1.2]]),
            dict(site="b/site.json", exclude=[2]),
        ],
        matches=[[1, 12, 32], [2, 8, 92], [2, 11, 11]],
    )
    path = folder / "clips.json"
    path.write_text(json.dumps(job))
    return path


class RefinementTests(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.path = wall_case(self.root)

    def test_cli_chain_without_images(self):
        problem, refined, report = (self.root / x for x in ("problem.npz", "refined.npz", "metrics.csv"))
        with patch("sys.argv", ["prepare", str(self.path), "--out", str(problem)]):
            prepare.main()
        with patch("sys.argv", ["solve", str(problem), "--out", str(refined)]):
            solve.main()
        with patch(
            "sys.argv",
            ["evaluate", str(problem), str(refined), str(self.root / "lidar.npy"), "--out", str(report)],
        ):
            evaluate.main()
        with np.load(problem) as db, np.load(refined) as solved:
            frame, before, after = evaluate.distances(db, solved, np.load(self.root / "lidar.npy"))
            self.assertEqual(np.unique(frame).tolist(), [3, 6, 8, 12])
            self.assertLess(np.median(after), np.median(before) / 2)
            np.testing.assert_allclose(np.linalg.det(solved["poses_c2w"][:, :3, :3]), 1, atol=1e-10)
            # Correcting world points must agree with applying the updated pose to scaled depths.
            c = db["poses_c2w"]
            d = solved["poses_c2w"]
            points = c[:, :3, 3] + 2.05 * c[:, :3, 2]
            res = solve.correct(
                points, np.arange(len(c)), c[:, :3, 3], (solved["dp"], solved["R"], solved["ls"])
            )
            np.testing.assert_allclose(
                res, d[:, :3, 3] + 2.05 * d[:, :3, 2] * solved["depth_scale"][:, None]
            )
        self.assertIn("all,4,", report.read_text())

    def test_clip_boundaries_and_frame_masks(self):
        db = prepare.prepare(self.path)
        self.assertEqual(db["anchors"][0, 0], 0)
        samples = db["samples"]
        self.assertTrue((samples[:, 6] > 0).all())
        self.assertTrue((samples[:, 8] >= 5).all())
        np.testing.assert_allclose(samples[:, 1], 2.05, atol=1e-6)
        # There is no temporal link from the end of clip A to the beginning of clip B.
        i, j, w = solve.prior_edges(db["poses_c2w"], db["temporal"], db["matches"])
        self.assertEqual(len(i), 11)
        self.assertNotIn((5, 6), set(zip(i, j)))
        self.assertEqual((i[-1], j[-1]), (0, 11))
        self.assertLess(w[-1], 0.1)
        chosen, *_ = solve.select(samples, db["fit_frames"], 20)
        self.assertEqual(np.unique(chosen).tolist(), [0, 1, 3, 4, 6, 8, 9, 10])
        with self.assertRaisesRegex(ValueError, "留出评估"):
            evaluate.distances(db, {}, db["scan"], frames=[1])

    def test_knots_and_bad_ids(self):
        initial = prepare.interpolate(3, [[1, 0.0, 0.0, 0.0, 1.0], [3, 1.0, 0.5, 10.0, 1.1]])
        np.testing.assert_allclose(initial[1], [0.5, 0.25, 5.0, 1.05])
        for bad in (0, -1, 0.5, 7):
            with self.assertRaises(ValueError):
                prepare.zero_based(bad, 6)
        cfg = self.root / "b/site.json"
        cfg.write_text(json.dumps(dict(json.loads(cfg.read_text()), map_id="different")))
        with self.assertRaisesRegex(ValueError, "同一版本"):
            prepare.prepare(self.path)

    def test_no_geometric_support(self):
        db = prepare.prepare(self.path)
        db["fit_frames"][:] = False
        with self.assertRaisesRegex(ValueError, "点面对应"):
            solve.refine(**db)
        db["fit_frames"][:] = True
        db["scan"][:, 1] += 4
        with self.assertRaisesRegex(ValueError, "点面对应"):
            solve.refine(**db)
