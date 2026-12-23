"""Grid and replay diagnostics use synthetic metric positions only."""

import sys
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from audit_replay import audit, check_box, delta
from edge_plan import grid_from_points, make_grid, trial
from edge_replay import replay, write


class RouteTests(unittest.TestCase):
    def setUp(self):
        self.entry = dict(
            status="reviewed",
            id="a/1",
            region="东区",
            name="展柜",
            aliases=["展台"],
            feature="铭牌",
            surface_xyz_m=[1.5, 1.7, 1.2],
        )
        self.poi = dict(map_id="x", objects=[self.entry])
        self.stands = dict(map_id="x", stand_m={"a/1": [1.525, 1.025]})
        self.g = np.ones((40, 40), bool)
        self.start = [0.525, 1.025]

    def run_plan(self, q="展台"):
        return trial(self.poi, self.stands, make_grid("x", [0, 0], self.g, "lab"), self.start, q, 100)

    def test_alias_to_stand_without_surface_or_actuation(self):
        out = self.run_plan("东区展台")
        self.assertEqual(out["length_m"], 1)
        self.assertEqual(out["path_m"][-1], self.stands["stand_m"]["a/1"])
        self.assertNotEqual(out["path_m"][-1], self.entry["surface_xyz_m"][:2])
        self.assertIsNone(out["navigation_goal"])

    def test_unknown_ambiguous_no_stand_stale_map(self):
        self.assertEqual(self.run_plan("不存在")["status"], "unknown")
        self.poi["objects"].append(dict(self.entry, region="西区", id="b/1"))
        self.assertEqual(self.run_plan()["status"], "ambiguous")
        self.assertEqual(self.run_plan("西区展台")["status"], "missing_stand")
        self.stands["map_id"] = "y"
        with self.assertRaises(ValueError):
            self.run_plan("东区展台")

    def test_detour_and_blocked(self):
        self.g[15:25, 20] = False
        self.assertGreater(self.run_plan()["length_m"], 1)
        self.g[:, 20] = False
        self.assertEqual(self.run_plan()["status"], "no_path")
        self.assertEqual(self.run_plan()["path_m"], [])

    def test_only_grounded_clear_cells(self):
        points = np.array([[0.01, 0.01, 1.0]] * 3 + [[0.06, 0.01, 1.0]] * 3 + [[0.06, 0.01, 1.20]])
        grid = grid_from_points(points, "x", [0, 0, 150, 100], floor_m=1)
        self.assertEqual(grid["ground"], ["100", "000"])

    def test_no_route_never_loads_model(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            self.g[:, 20] = False
            write(root / "blocked.json", self.run_plan())
            write(
                root / "replay.json",
                dict(routes=["blocked.json"], map_id="x", observations=[{}], interval_s=0.2),
            )
            args = SimpleNamespace(
                manifest=root / "replay.json", limit=None, out=root / "res", device="cpu", scenario=[]
            )
            with patch.dict(sys.modules, {"torch": None}):
                summary = replay(args)
            self.assertEqual(summary["scenarios"]["lab"], dict(status="no_path", steps=0))
            report = audit(args.manifest, args.out, [])["res"]
            self.assertEqual(report["pooled"], {"steps": 0})
            self.assertIsNone(report["peak_rss_bytes"])
            self.assertEqual(report["skipped"], {"lab": "no_path"})

    def test_box_in_world_not_camera_frame(self):
        # Forward in the FLU body frame is +Y in world space.
        pred = dict(
            current_pose_world=dict(position=[2, 1, 1.5], rotation_xyzw=[0, 0, 2**-0.5, 2**-0.5]),
            local_trajectory_ego=[[0.1, 0, 0], [0.75, 0, 0]],
            action_probabilities=[[0, 0, 1], [0, 0, 1]],
        )
        rows = [
            dict(
                frame=7,
                advice="前进",
                output=dict(prediction=pred, controller={"target_heading_deg": 0}),
            )
        ]
        risk = check_box(dict(radius_mm=300, path_m=[[2, 1], [2, 1.1]]), rows, [1.95, 1.9, 2.05, 2.1])
        self.assertEqual(risk["inside_first_count"], 0)
        self.assertEqual(risk["hits"][0]["slots"], [2])
        self.assertAlmostEqual(risk["min_predicted_m"], 0.15)
        self.assertEqual(delta(rows, rows)["max_slot_delta_m"], 0)


if __name__ == "__main__":
    unittest.main()
