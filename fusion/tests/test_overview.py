"""Coverage must describe measured rows, including the ones without photos."""

import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np
from PIL import Image, ImageDraw
from plyfile import PlyData, PlyElement

from sitefusion.catalog import write_json
from sitefusion.merge import vertices
from sitefusion.overview import colours, projection, render, top_view


class OverviewTests(unittest.TestCase):
    def test_all_rows_at_equal_xy_scale_and_colour_vote(self):
        points = [[1, 2, 0], [5, 4, 0]] + [[3, 3, z] for z in range(7)]
        rows = vertices(np.array(points, dtype="f4"))
        # All points have identical grey RGB. Only the source fields distinguish them.
        rows["clip_id"][-3:] = [1, 2, 2]
        rows["has_rgb"][-3:] = 1
        density, source = projection(rows, 2, 9, 9)
        self.assertEqual(density.sum(), len(rows))
        self.assertEqual((density[6, 0], density[2, 8], density[4, 4]), (1, 1, 7))
        self.assertEqual(source[4, 4], 2)
        self.assertEqual(source[6, 0], 0)
        # One vertical column with a tie lands at the centre.
        density, source = projection(rows[-3:-1], 2, 9, 9)
        self.assertEqual((density[4, 4], source[4, 4]), (2, 1))

    def test_adjacent_measured_bins_keep_their_own_colours(self):
        rows = vertices(np.array([[0, 0, 0], [1, 0, 0], [2, 0, 0]], dtype="f4"))
        rows["clip_id"] = [1, 2, 0]
        rows["has_rgb"] = [1, 1, 0]
        pixels = np.asarray(top_view(rows, colours(2), 3, 3))
        self.assertEqual(len(np.unique(pixels[1], axis=0)), 3)

    def test_small_map_many_groups_no_private_labels_or_clipping(self):
        rows = vertices(np.zeros((10, 3), dtype="f4"))
        rows["x"] = np.arange(10)
        rows["clip_id"] = np.arange(10)
        rows["has_rgb"][1:] = 1
        clips = [
            {
                "clip_id": i,
                "site": "private",
                "frames": 125000,
                "eligible_frames": 25000,
                "retained_points": int(i < 10),
            }
            for i in range(1, 11)
        ]
        report = {
            "map_id": "private",
            "lidar_points": 10,
            "colored_points": 9,
            "clips": clips,
        }
        labels = []
        bounds = []
        original = ImageDraw.ImageDraw.text

        def check_label(draw, xy, text, **kwargs):
            labels.append(text)
            bounds.append(
                draw.textbbox(xy, text, font=kwargs["font"], anchor=kwargs["anchor"])
            )
            original(draw, xy, text, **kwargs)

        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            write_json(folder / "fusion.json", report)
            PlyData([PlyElement.describe(rows, "vertex")]).write(
                str(folder / "fused.ply")
            )
            out = folder / "overview.png"
            with patch.object(ImageDraw.ImageDraw, "text", check_label):
                render(folder, out, language="en")
            self.assertIn("90.0%", labels)
            self.assertIn("250,000 / 1,250,000", labels)
            self.assertIn("#10", labels)
            self.assertIn("0 points", labels)
            self.assertNotIn("private", " ".join(labels))
            with Image.open(out) as image:
                self.assertEqual(image.format, "PNG")
                self.assertEqual(image.info, {})
                for i, (x, y, right, bottom) in enumerate(bounds):
                    self.assertTrue(0 <= x < right <= image.width, labels[i])
                    self.assertTrue(0 <= y < bottom <= image.height, labels[i])
                    for x2, y2, r2, b2 in bounds[:i]:
                        self.assertTrue(
                            right <= x2 or x >= r2 or bottom <= y2 or y >= b2, labels[i]
                        )
                image.verify()
            # An old report with different retained counts cannot describe this PLY.
            clips[-1]["retained_points"] = 1
            write_json(folder / "fusion.json", report)
            with self.assertRaisesRegex(ValueError, "fused.ply"):
                render(folder, out, language="en")

    def test_merge_without_colour_has_no_cloud(self):
        with tempfile.TemporaryDirectory() as tmp:
            write_json(Path(tmp) / "fusion.json", {"colored_points": 0})
            with self.assertRaisesRegex(ValueError, "fused.ply"):
                render(tmp, Path(tmp) / "coverage.png", language="en")
