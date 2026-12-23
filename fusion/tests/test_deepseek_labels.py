"""Synthetic photos and responses only. Never read a token or start a network request."""

import base64
import io
import json
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import patch

from PIL import Image

import deepseek_labels as labels
from sitefusion.catalog import Catalog
from sitefusion.proposals import ingest


class LabelTests(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.out = self.root / "preview"
        self.cfg = {"site": "synthetic", "map_id": "test-map", "frames": ".", "title": "测试"}
        self.config = self.root / "site.json"
        self.config.write_text(json.dumps(self.cfg), encoding="utf-8")
        for f in [1, 2, 3]:
            Image.new("RGB", (64, 48), (f * 20, 100, 170)).save(self.root / f"{f:04d}.jpg")
        self.args = [
            str(self.config),
            "--out",
            str(self.out),
            "--name",
            "测试柜",
            "--feature",
            "左上角按钮",
            "--id",
            "unit-01",
            "--region",
            "私有区域",
            "--alias",
            "本地别名",
            "--frames",
            "1",
            "3",
        ]
        self.crop = ["--crop", "10", "4", "51", "25"]

    def run_mock(self, reply):
        with patch.object(labels.ds, "request", return_value={"reply": reply}) as request:
            result = labels.run(labels.parse_args(self.args + self.crop + ["--send-to-deepseek"]))
        request.assert_called_once()
        return result, request.call_args.args[0]

    def test_preview_does_not_call_client(self):
        with patch.object(labels.ds, "request", side_effect=AssertionError):
            self.assertIsNone(labels.run(labels.parse_args(self.args)))
        self.assertEqual(
            sorted(p.name for p in self.out.iterdir()),
            ["crop_0001.jpg", "crop_0003.jpg", "request_summary.json"],
        )
        summary = json.loads((self.out / "request_summary.json").read_text(encoding="utf-8"))
        self.assertEqual(summary["crop_xyxy"], [0, 0, 64, 48])
        self.assertEqual(summary["frames"], [1, 3])

    def test_pixels_payload_and_pending_only_import(self):
        response = {
            "frames": {
                "1": {"P1": [500, 500], "status": "reviewed", "source": "manual"},
                "2": {"P1": [0, 0]},
                "3": {"P1": [1000, 1000]},
            },
            "navigation_goal": [1, 2, 3],
        }
        result, body = self.run_mock(response)
        self.assertEqual(body["model"], "deepseek-flash")
        self.assertEqual(body["response_format"], {"type": "json_object"})
        content = body["messages"][0]["content"]
        self.assertEqual([p["text"] for p in content[1::2]], ["图号 1", "图号 3"])
        for word in ("私有区域", "本地别名", "test-map", "竖边", "navigation_goal"):
            self.assertNotIn(word, json.dumps(body, ensure_ascii=False))
        self.assertIn("左上角按钮", content[0]["text"])
        for f, part in zip([1, 3], content[2::2]):
            raw = base64.b64decode(part["image_url"]["url"].split(",")[1])
            self.assertEqual(raw, (self.out / f"crop_{f:04d}.jpg").read_bytes())
            with Image.open(io.BytesIO(raw)) as im:
                self.assertEqual(im.size, (41, 21))
        self.assertEqual(result["image_wh"], [64, 48])
        (item,) = result["candidates"]
        self.assertEqual(item["views"], [dict(frame=1, uv=[30, 14]), dict(frame=3, uv=[50, 24])])
        self.assertEqual(item["aliases"], ["本地别名"])
        self.assertNotIn("navigation_goal", result)
        disk = json.loads((self.out / "proposals.json").read_text(encoding="utf-8"))
        ds = SimpleNamespace(
            cfg=self.cfg, w=64, h=48, ok=[True] * 3, frame_path=lambda f: self.root / f"{f:04d}.jpg"
        )
        cat = Catalog(ds, self.root / "test-catalog")
        (obj,) = ingest(cat, disk)
        self.assertEqual(obj["status"], "draft")
        self.assertTrue(all(v["state"] == "pending" and v["source"] == "imported" for v in obj["views"]))
        for k in ("fit", "surface_xyz_m", "navigation_goal"):
            self.assertIsNone(obj[k])
        with self.assertRaises(ValueError):
            cat.save(
                dict(obj, status="reviewed", views=[dict(v, state="accepted") for v in obj["views"]])
            )

    def test_null_missing_and_out_of_scope(self):
        for frames in [{}, {"1": {"P1": None}, "3": None}, {"2": {"P1": [5, 9]}}]:
            result, _ = self.run_mock({"frames": frames})
            self.assertEqual(result["candidates"], [])
        result, _ = self.run_mock({"frames": {"1": {"P1": None}, "3": {"P1": [0, 0]}}})
        self.assertEqual(result["candidates"][0]["views"], [dict(frame=3, uv=[10, 4])])

    def test_malformed_model_reply_cannot_create_proposals(self):
        for val in [[3], [False, 4], [50, 1001], ["100", 20], [-2, 100], {"x": 5, "y": 7}]:
            with self.subTest(val=val), self.assertRaises(ValueError):
                self.run_mock({"frames": {"1": {"P1": val}}})
        with self.assertRaises(ValueError):
            self.run_mock({"wrong": {}})
        self.assertFalse((self.out / "proposals.json").exists())

    def test_invalid_bounds_are_not_sent(self):
        for box in [[0, 0, 65, 48], [5, 4, 5, 9], [-1, 0, 40, 20]]:
            args = labels.parse_args(self.args + ["--crop", *map(str, box), "--send-to-deepseek"])
            with (
                patch.object(labels.ds, "request", side_effect=AssertionError),
                self.assertRaises(ValueError),
            ):
                labels.run(args)


if __name__ == "__main__":
    unittest.main()
