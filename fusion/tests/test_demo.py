"""Verify the field overlay against a wall of known geometry, entirely offline."""

import base64
import json
import unittest
import zlib
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from demo.build import export, site_points

if __package__:
    from .test_workbench import WALL, make_site, save
else:
    from test_workbench import WALL, make_site, save


def unpack(payload, name, dtype):
    raw = zlib.decompress(base64.b64decode(payload[name]))
    return np.frombuffer(raw, dtype=dtype).reshape(-1, 3)


class OverlayTests(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.base = Path(tmp.name)
        save(
            self.base / "quality.json",
            dict(
                fit_count=3,
                check_count=1,
                inliers=3,
                scale_m_per_unit=1.0,
                fit_rmse_m=0.0,
                check_rmse_m=0.02,
                check_max_m=0.02,
                anchors=[
                    dict(
                        role="check" if i == 0 else "fit",
                        name=f"wall-{i}",
                        target_m=point,
                        predicted_m=[0, 2.02, 1] if i == 0 else point,
                        inlier=None if i == 0 else True,
                        error_m=0.02 if i == 0 else 0,
                    )
                    for i, point in enumerate(WALL)
                ],
            ),
        )

    def test_viewer_offline_payload(self):
        # Only the first frame is eligible. On its lattice discard one low score and one depth hole.
        quality = np.full((2, 48, 64), 5.0)
        quality[0, 0, 0] = 1.0
        depth = np.full_like(quality, 2.0)
        depth[0, 0, 8] = np.nan
        title = "一楼 </script> 试验"
        site = make_site(self.base, centres=[0.25, 0.5], confidence=quality, depth=depth, title=title)
        data = site_points(site, lidar_step=2, pixel_step=8)
        page = self.base / "review" / "fusion.html"
        export(data, page)
        html = page.read_text(encoding="utf-8")
        raw = html.split('<script id="scene" type="application/json">', 1)[1].split("</script>", 1)[0]
        payload = json.loads(raw)
        self.assertNotIn(str(self.base), html)
        self.assertEqual(payload["title"], title)
        self.assertTrue(payload["private"])
        self.assertEqual(payload["frames_ok"], [True, False])
        self.assertEqual(payload["anchors"][0]["error_cm"], 2.0)
        self.assertEqual(payload["stats"]["check_rmse_cm"], 2.0)
        self.assertEqual(payload["lidarCount"], 2)
        self.assertEqual(payload["visualCount"], 46)
        xyz = unpack(payload, "xyz", "<i4")
        np.testing.assert_array_equal(xyz[:2], np.array(WALL[::2]) * 1000)
        np.testing.assert_array_equal(xyz[2:, 1], 2000)
        np.testing.assert_array_equal(xyz[2], [-750, 2000, 2500])
        np.testing.assert_array_equal(payload["forward"], [[0, 1, 0], [0, 1, 0]])
        self.assertEqual(unpack(payload, "rgb", "u1").shape, (46, 3))

    def test_no_usable_frame(self):
        site = make_site(self.base, centres=[0.25], eligible=[False])
        with self.assertRaisesRegex(ValueError, "没有通过配准核验"):
            site_points(site, lidar_step=1, pixel_step=4)
