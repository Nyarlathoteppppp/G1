"""Geometry-only handoff from the exported G1 and LingBot-Map point clouds."""

import csv
import json
import tempfile
import unittest
from pathlib import Path

import numpy as np
from cloud_pair import register, xyz
from plyfile import PlyData


def write_ply(path, points, visual):
    """Write the binary layouts from mobile.ply and scene.ply without using the reader."""
    fields = [("float", name, "<f4") for name in "xyz"]
    if visual:
        fields.extend(("uchar", name, "u1") for name in ("red", "green", "blue"))
    fields.append(("float", "confidence" if visual else "intensity", "<f4"))
    vertices = np.empty(len(points), dtype=[(name, dt) for _, name, dt in fields])
    for name, col in zip("xyz", points.T):
        vertices[name] = col
    if visual:
        vertices["red"] = np.arange(len(points)) + 10
        vertices["green"] = 255
        vertices["blue"] = 7
        vertices["confidence"] = np.arange(len(points)) + 1.75
    else:
        vertices["intensity"] = 5
    with path.open("wb") as f:
        header = ["ply", "format binary_little_endian 1.0", f"element vertex {len(points)}"]
        header.extend(f"property {kind} {name}" for kind, name, _ in fields)
        f.write(("\n".join(header) + "\nend_header\n").encode("ascii"))
        vertices.tofile(f)
    return vertices


class CloudPairTest(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        root = Path(temp.name)
        self.visual, self.lidar = root / "scene.ply", root / "mobile.ply"
        self.pairs, self.out = root / "pairs.json", root / "fit"
        self.raw = np.array(
            [[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1], [1, 1, 0], [0, 1, 1], [1, 0, 1]], dtype=float
        )
        self.matrix = np.array([[0, -2, 0, 10], [2, 0, 0, 20], [0, 0, 2, 30], [0, 0, 0, 1]], dtype=float)
        self.expected = self.raw @ self.matrix[:3, :3].T + self.matrix[:3, 3]
        target = self.expected.copy()
        target[4, 0] += 5  # One bad correspondence among the five fit pairs.
        target[5, 1] += 0.3
        target[6, 2] -= 0.4
        self.target = target[::-1]  # Point numbers need not agree across files.
        self.vertices = write_ply(self.visual, self.raw, True)
        write_ply(self.lidar, self.target, False)
        self.anchors = [
            {
                "name": f"p{i}",
                "role": "fit" if i < 5 else "check",
                "visual_index": i,
                "lidar_index": 6 - i,
            }
            for i in range(7)
        ]

    def run_fit(self):
        self.pairs.write_text(json.dumps({"anchors": self.anchors}))
        return register(self.lidar, self.visual, self.pairs, self.out)

    def test_exported_pair_preserves_pixels_and_reports_independent_checks(self):
        originals = [p.read_bytes() for p in (self.lidar, self.visual)]
        stats = self.run_fit()
        report = json.loads((self.out / "transform.json").read_text())
        self.assertEqual(stats["fit_inlier_count"], 4)
        self.assertEqual(stats["check_count"], 2)
        self.assertAlmostEqual(stats["check_rmse_cm"], np.sqrt(1250), places=3)
        self.assertAlmostEqual(stats["check_max_cm"], 40, places=3)
        np.testing.assert_allclose(report["matrix_4x4"], self.matrix, atol=1e-10)
        result = PlyData.read(str(self.out / "visual_in_lidar.ply"))["vertex"].data
        np.testing.assert_allclose(xyz(result), self.expected)
        for field in ("red", "green", "blue", "confidence"):
            np.testing.assert_array_equal(result[field], self.vertices[field])
        with (self.out / "residuals.csv").open() as f:
            rows = list(csv.DictReader(f))
        self.assertEqual([r["fit_inlier"] for r in rows], ["1"] * 4 + ["0", "", ""])
        self.assertEqual([p.read_bytes() for p in (self.lidar, self.visual)], originals)
        with self.assertRaises(FileExistsError):
            self.run_fit()

    def test_npy_and_manual_xyz_use_native_scale_and_metres(self):
        self.lidar = self.lidar.with_suffix(".npy")
        np.save(self.lidar, np.column_stack([self.target, np.ones(len(self.target))]))
        for a in self.anchors:
            a["visual_xyz"] = self.raw[a.pop("visual_index")].tolist()
            a["lidar_xyz"] = self.target[a.pop("lidar_index")].tolist()
        self.anchors[-1]["lidar_xyz"][2] -= 1
        stats = self.run_fit()
        self.assertAlmostEqual(stats["check_max_cm"], 140)
        np.testing.assert_allclose(
            json.loads((self.out / "transform.json").read_text())["matrix_4x4"], self.matrix, atol=1e-10
        )

    def test_negative_or_reused_pick_cannot_be_a_check(self):
        for bad, msg in [(-1, "整数点号"), (7, "整数点号"), (0, "重复点")]:
            self.anchors[-1]["visual_index"] = bad
            with self.subTest(bad=bad), self.assertRaisesRegex(ValueError, msg):
                self.run_fit()
        self.assertFalse(self.out.exists())

    def test_holdout_required(self):
        self.anchors = self.anchors[:5]
        with self.assertRaisesRegex(ValueError, "独立的 check"):
            self.run_fit()

    def test_mixed_numbering_system_on_one_side(self):
        self.anchors[0]["visual_xyz"] = [0, 0, 0]
        with self.assertRaisesRegex(ValueError, "不能混用"):
            self.run_fit()


if __name__ == "__main__":
    unittest.main()
