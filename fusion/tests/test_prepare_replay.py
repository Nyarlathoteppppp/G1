"""Rebuild a flat scene through the public replay entry point without any model."""

import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from scipy.spatial.transform import Rotation

from edge_plan import make_grid
from edge_replay import read
from prepare_replay import prepare

if __package__:
    from .test_workbench import make_site, save
else:
    from test_workbench import make_site, save


class CreateReplay(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = self.root = Path(tmp.name)
        self.site = make_site(root / "clip")
        item = dict(
            status="reviewed",
            id="s/1",
            name="展台",
            region="东",
            aliases=[],
            feature="角落",
            surface_xyz_m=[0, 2, 1],
        )
        self.poi = save(root / "p.json", dict(map_id="v1", objects=[item]))
        self.stands = save(root / "s.json", dict(map_id="v1", stand_m={"s/1": [0, 0.6]}))
        self.g = np.ones((40, 40), bool)
        self.dest = root / "case"

    def create(self, map_id="v1", last=5):
        grid = save(self.root / "grid.json", make_grid(map_id, [-1000, -1000], self.g, "m"))
        return prepare(self.site, self.poi, self.stands, grid, "东展台", 2, last, 0.2, 100, self.dest)

    def test_camera_and_route(self):
        path = self.create()
        self.assertEqual(path["status"], "candidate")
        self.assertEqual(path["start_m"], [0, 0])
        spec = read(self.dest / "replay.json")
        self.assertEqual(spec["route_z_m"], 1.0)
        self.assertEqual(spec["routes"], ["route.json"])
        self.assertEqual([a["frame"] for a in spec["observations"]], [2, 3, 4, 5])
        for obs in spec["observations"]:
            forward = Rotation.from_quat(obs["rotation_xyzw"]).apply([1, 0, 0])
            np.testing.assert_allclose(forward, [0, 1, 0], atol=1e-6)
            self.assertTrue((self.dest / obs["rgb"]).is_file())

    def test_no_path_no_photos(self):
        self.g[22, :] = False
        self.assertEqual(self.create()["status"], "no_path")
        self.assertEqual(list(self.dest.iterdir()), [self.dest / "route.json"])

    def test_mismatched_map(self):
        with self.assertRaisesRegex(ValueError, "底图"):
            self.create(map_id="v2")

    def test_bad_pose_is_not_interpolated(self):
        with self.assertRaisesRegex(ValueError, "未通过"):
            self.create(last=6)
        self.assertFalse((self.dest / "replay.json").exists())
