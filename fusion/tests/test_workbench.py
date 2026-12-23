"""Synthetic site contract. No robot, sample checkout, GUI or server is needed."""

import copy
import io
import json
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from PIL import Image

from sitefusion import geometry, paint, poi, proposals
from sitefusion.catalog import Catalog
from sitefusion.data import Dataset

# Camera +x to map +X, +y to -Z, +z to +Y. One pixel on the wall is 1/16 m.
K = np.array([[32.0, 0.0, 32.0], [0.0, 32.0, 24.0], [0.0, 0.0, 1.0]])
R = np.array([[1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]])
CENTRES = np.array([-0.25, 0.0, 0.25, 0.5, 0.75, 1.0])
TARGET = [0.0, 2.0, 1.0]
WALL = [TARGET, [-0.5, 2.0, 1.25], [0.5, 2.0, 1.25], [0.0625, 2.0, 1.0]]


def save(path, data):
    path.write_text(json.dumps(data, ensure_ascii=False), encoding="utf-8")
    return path


def make_site(
    folder,
    site="hall",
    *,
    map_id="v1",
    centres=CENTRES,
    points=WALL,
    eligible=None,
    depth=None,
    confidence=None,
    colors=None,
    **extra,
):
    """Materialize only small temporary inputs for the public file adapters."""
    folder.mkdir(parents=True, exist_ok=True)
    n = len(centres)
    poses = np.tile(np.eye(4), (n, 1, 1))
    poses[:, :3, :3] = R
    poses[:, 0, 3] = centres
    poses[:, 2, 3] = 1.0
    if eligible is None:
        eligible = [True] * (n - 1) + [False]
    np.savez(
        folder / "poses.npz",
        poses_c2w=poses,
        intrinsics=np.tile(K, (n, 1, 1)),
        paint_eligible=np.array(eligible, dtype=bool),
    )
    np.save(folder / "map.npy", np.asarray(points, dtype="f4"))
    np.save(folder / "support.npy", np.c_[np.arange(len(points)), 8 + np.arange(len(points))])
    np.save(folder / "depth.npy", np.full((n, 48, 64), 2.0, "f4") if depth is None else depth)
    np.save(folder / "conf.npy", np.full((n, 48, 64), 5.0, "f4") if confidence is None else confidence)
    for f in range(1, n + 1):
        color = (82, 100, 138) if colors is None else colors[f - 1]
        Image.new("RGB", (64, 48), color).save(folder / f"{f:04d}.jpg", quality=95)
    cfg = dict(
        site=site,
        title="合成平面",
        map_id=map_id,
        frames=".",
        poses="poses.npz",
        depth="depth.npy",
        confidence="conf.npy",
        lidar="map.npy",
        support="support.npy",
        output="review",
        min_confidence=3.5,
        region="东区",
    )
    cfg.update(extra)
    return save(folder / "site.json", cfg)


def mark(f, source="manual", state="accepted", uv=None):
    if uv is None:
        uv = [32.0 - 16.0 * float(CENTRES[f - 1]), 24.0]
    return dict(frame=f, uv=uv, state=state, source=source)


def item(*views, status="draft", region="东区", **extra):
    row = dict(
        name="饮水机",
        aliases=[" Water ", "Water", "饮水机", "  "],
        region=region,
        feature="出水按钮",
        status=status,
        views=list(views),
    )
    row.update(extra)
    return row


class SyntheticTest(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)

    def dataset(self, **kwargs):
        return Dataset(make_site(self.root, **kwargs))


class GeometryTests(SyntheticTest):
    def test_metric_depth_projection_and_frame_metadata(self):
        (self.root / "camera.csv").write_text(
            "frame,region,support_n,support_10\n2,走廊,20,15\n6,入口,0,0\n", encoding="utf-8"
        )
        ds = self.dataset(camera_csv="camera.csv")
        meta = ds.describe()
        self.assertEqual((meta["width"], meta["height"], meta["initial_frame"]), (64, 48, 1))
        self.assertEqual(meta["frames"][1]["region"], "走廊")
        self.assertAlmostEqual(meta["frames"][1]["support"], 0.75)
        self.assertIsNone(meta["frames"][5]["support"])
        self.assertFalse(meta["frames"][5]["eligible"])
        with Image.open(io.BytesIO(ds.top_png)) as im:
            self.assertEqual(im.format, "PNG")
        projections, z = geometry.project_all(ds, TARGET)
        np.testing.assert_allclose(projections, [mark(f)["uv"] for f in range(1, 7)])
        np.testing.assert_allclose(z, 2.0)
        # Off-axis pixel distinguishes axial depth from Euclidean range.
        uv, axial = ds.project(2, np.array(WALL[1]))
        np.testing.assert_allclose(uv, [20.0, 20.0])
        self.assertAlmostEqual(axial, 2.0)
        p, dz, spread, quality = ds.patch(2, uv)
        np.testing.assert_allclose(p, WALL[1])
        self.assertEqual((dz, spread, quality), (2.0, 0.0, 5.0))

    def test_ordered_ply_with_stride_and_transform(self):
        # The PLY branch stores local points at every other pixel, before translation.
        cfg = make_site(self.root, scene_ply="local.ply", stride=2)
        v, u = np.mgrid[:48:2, :64:2]
        a = np.zeros((6, 24, 32), dtype=[("xyz", "<f4", 3), ("rgb", "u1", 3), ("q", "<f4")])
        a["xyz"][..., 0] = (u - 32) / 16
        a["xyz"][..., 1] = 2.0
        a["xyz"][..., 2] = -(v - 24) / 16
        a["q"] = 5.0
        with (self.root / "local.ply").open("wb") as f:
            header = [
                "ply",
                "format binary_little_endian 1.0",
                f"element vertex {a.size}",
                "property float x",
                "property float y",
                "property float z",
                "property uchar red",
                "property uchar green",
                "property uchar blue",
                "property float q",
                "end_header",
            ]
            f.write(("\n".join(header) + "\n").encode("ascii"))
            a.tofile(f)
        with np.load(self.root / "poses.npz") as archive:
            poses = dict(archive)
        mapping = np.tile(np.eye(4), (6, 1, 1))
        mapping[:, :3, 3] = poses["poses_c2w"][:, :3, 3]
        np.savez(self.root / "poses.npz", **poses, optimized_to_mobile=mapping)
        ds = Dataset(cfg)
        self.assertEqual(ds.step, 2)
        np.testing.assert_allclose(ds.patch(0, [36, 24])[0], TARGET)
        self.assertEqual(geometry.fit(ds, [mark(1), mark(3)])["lidar_row"], 0)
        idx, pixels, _, _ = paint.visible(ds, 1)
        np.testing.assert_array_equal(pixels[idx == 0], [[36, 24]])

    def test_invalid_depth_shapes_and_missing_pixels(self):
        with self.assertRaises(ValueError):
            self.dataset(depth=np.ones((6, 64, 48)))
        with self.assertRaises(ValueError):
            self.dataset(confidence=np.ones((5, 48, 64)))
        ds = self.dataset(depth=np.zeros((6, 48, 64)))
        with self.assertRaises(ValueError):
            ds.patch(0, [36, 24])

    def test_single_and_multiple_independent_marks_use_real_lidar_row(self):
        ds = self.dataset()
        self.assertIsNone(geometry.fit(ds, []))
        one = geometry.fit(ds, [mark(1)])
        self.assertEqual((one["lidar_row"], one["scans"], one["used"]), (0, 8, 1))
        self.assertTrue(one["warnings"])
        two = geometry.fit(ds, [mark(1), mark(3, "corrected")])
        self.assertEqual(two["xyz"], TARGET)
        self.assertEqual(two["xyz"], ds.xyz[two["lidar_row"]].tolist())
        self.assertEqual(two["used"], 2)
        self.assertAlmostEqual(two["baseline_m"], 0.5)
        self.assertAlmostEqual(two["median_px"], 0.0)
        self.assertAlmostEqual(two["gap_cm"], 0.0)
        self.assertEqual([r["frame"] for r in two["residuals"]], [1, 3])
        self.assertFalse(two["warnings"])

    def test_view_filter_and_candidate_selection(self):
        ds = self.dataset(review_views=2)
        selected = [mark(1), mark(2, "projection", "rejected")]
        suggested = geometry.suggest(ds, selected)["suggestions"]
        self.assertEqual(len(suggested), 2)
        self.assertEqual(suggested[0]["frame"], 5)
        self.assertTrue(
            all(
                v["state"] == "pending" and v["source"] == "projection" and v["frame"] in (3, 4, 5)
                for v in suggested
            )
        )
        only = geometry.suggest(ds, selected, frames=[1, 2, 3, 6])["suggestions"]
        self.assertEqual([v["frame"] for v in only], [3])
        self.assertEqual(only[0]["uv"], [28.0, 24.0])
        self.assertEqual(selected, [mark(1), mark(2, "projection", "rejected")])
        with self.assertRaises(ValueError):
            geometry.suggest(ds, [], frames=[1])
        with self.assertRaises(ValueError):
            geometry.suggest(ds, selected, frames=[0])

    def test_suggestions_skip_wrong_depth_jumps_low_confidence_and_empty_depth(self):
        depth = np.full((6, 48, 64), 2.0, "f4")
        depth[1] = 1.0
        depth[2, 24, 27] = 2.5
        depth[4] = 0.0
        q = np.full_like(depth, 5.0)
        q[3] = 1.0
        ds = self.dataset(depth=depth, confidence=q)
        self.assertEqual(geometry.suggest(ds, [mark(1)])["suggestions"], [])
        self.assertTrue(geometry.fit(ds, [mark(1), mark(3)])["warnings"])

    def test_duplicate_ineligible_and_invalid_views(self):
        ds = self.dataset()
        bad = [
            [mark(1), mark(1, "projection", "rejected")],
            [mark(6)],
            [mark(1, "undocumented")],
            [mark(1, state="done")],
        ]
        bad.extend([[mark(f, uv=[32, 24])] for f in [0, -1, 7, True, 1.5, "2"]])
        bad.extend([[mark(2, uv=p)] for p in [[-1, 0], [0, 48], [64, 0], [np.nan, 0]]])
        for views in bad:
            with self.subTest(views=views), self.assertRaises(ValueError):
                geometry.normalise_views(ds, views)
        self.assertEqual(
            geometry.normalise_views(ds, [mark(6, "imported", "rejected")])[0]["state"], "rejected"
        )


class ReviewTests(SyntheticTest):
    def test_automatic_and_rejected_views_do_not_count_as_independent(self):
        cat = Catalog(self.dataset())
        for src in ("projection", "imported"):
            with self.subTest(src=src):
                views = [mark(1), mark(2, src), mark(3, "manual", "rejected")]
                row = cat.save(item(*views))
                self.assertEqual(row["fit"]["used"], 1)
                with self.assertRaises(ValueError):
                    cat.save(dict(row, status="reviewed"))
                self.assertIsNone(cat.save(item(mark(2, src)))["fit"])
        self.assertFalse(poi.publish([cat.read()])["objects"])

    def test_review_recomputes_fit_and_rejects_pending_or_distant_mark(self):
        cat = Catalog(self.dataset())
        with self.assertRaises(ValueError):
            cat.save(item(mark(1), mark(3), mark(4, "projection", "pending"), status="reviewed"))
        with self.assertRaises(ValueError):
            cat.save(item(mark(1), mark(3), mark(4, uv=[42.0, 24.0]), status="reviewed"))
        self.assertEqual(cat.read()["objects"], [])
        row = cat.save(
            item(
                mark(1),
                mark(3, "corrected"),
                mark(4, "projection", "rejected"),
                status="reviewed",
                surface_xyz_m=[9.0, 9.0, 9.0],
                navigation_goal=[1.0, 2.0],
                fit={"used": 77, "lidar_row": 999},
            )
        )
        self.assertEqual(row["fit"]["used"], 2)
        self.assertEqual(row["fit"]["lidar_row"], 0)
        self.assertEqual(row["aliases"], ["Water"])
        self.assertEqual(row["surface_xyz_m"], TARGET)
        self.assertIsNone(row["navigation_goal"])
        self.assertEqual(Catalog(cat.ds).read()["objects"], [row])

    def test_unsupported_draft_keeps_original_views_but_cannot_be_reviewed(self):
        cat = Catalog(self.dataset())
        views = [mark(1, uv=[52.0, 24.0]), mark(3, uv=[44.0, 24.0])]
        row = cat.save(item(*views))
        self.assertIsNone(row["fit"])
        self.assertIsNone(row["surface_xyz_m"])
        self.assertTrue(row["fit_error"])
        self.assertEqual(row["views"], views)
        with self.assertRaises(ValueError):
            cat.save(dict(row, status="reviewed"))
        self.assertEqual(cat.read()["objects"], [row])
        self.assertFalse(poi.publish([cat.read()])["objects"])
        fixed = cat.save(dict(row, status="reviewed", views=[mark(1), mark(3)]))
        self.assertFalse(fixed.get("fit_error"))
        self.assertEqual(fixed["surface_xyz_m"], TARGET)

    def test_invalid_draft_views_and_unknown_id_cannot_mutate_catalog(self):
        cat = Catalog(self.dataset())
        for row in (
            item(mark(1), mark(1)),
            item(mark(6)),
            item(mark(1), id="not-found"),
            item(mark(1), name=" "),
            item(mark(1), status="approved"),
        ):
            with self.subTest(row=row), self.assertRaises(ValueError):
                cat.save(row)
        self.assertEqual(cat.read()["objects"], [])

    def test_initial_human_observations_are_drafts(self):
        save(
            self.root / "initial.json",
            [dict(id="a", name="茶水间 · 饮水机", feature="按钮", views=[[1, 36, 24], [3, 28, 24]])],
        )
        cat = Catalog(self.dataset(initial_objects="initial.json"))
        (obj,) = cat.read()["objects"]
        self.assertEqual((obj["name"], obj["region"], obj["status"]), ("饮水机", "茶水间", "draft"))
        self.assertEqual(obj["fit"]["used"], 2)
        self.assertFalse(poi.publish([cat.read()])["objects"])

    @staticmethod
    def inbox():
        candidate = dict(
            id="one", name="饮水机", status="reviewed", views=[mark(1), mark(3), dict(frame=2, uv=None)]
        )
        return dict(site="hall", map_id="v1", image_wh=[64, 48], candidates=[candidate])

    def test_imported_model_cannot_self_certify(self):
        cat = Catalog(self.dataset())
        (obj,) = proposals.ingest(cat, self.inbox())
        self.assertEqual(obj["status"], "draft")
        self.assertEqual(obj["views"], [mark(1, "imported", "pending"), mark(3, "imported", "pending")])
        self.assertIsNone(obj["fit"])
        views = [dict(v, state="accepted") for v in obj["views"]]
        with self.assertRaises(ValueError):
            cat.save(dict(obj, views=views, status="reviewed"))
        with self.assertRaises(ValueError):
            proposals.ingest(cat, self.inbox())
        self.assertEqual(cat.read()["objects"], [obj])

    def test_bad_or_duplicate_proposals_do_not_partially_import(self):
        cat = Catalog(self.dataset())
        inbox = self.inbox()
        (a,) = inbox["candidates"]
        cases = [
            dict(inbox, site="other"),
            dict(inbox, map_id="v2"),
            dict(inbox, image_wh=[128, 96]),
            dict(inbox, candidates=[a, a]),
            dict(inbox, candidates=[a, dict(a, id="two", views=[mark(0, uv=[0, 0])])]),
        ]
        for case in cases:
            with self.subTest(case=case), self.assertRaises(ValueError):
                proposals.ingest(cat, case)
            self.assertFalse(cat.read()["objects"])

    def test_map_id_site_units_and_duplicate_clips(self):
        cat = Catalog(self.dataset())
        doc = cat.read()
        for changes in (dict(map_id="v2"), dict(site="new")):
            other = Dataset(make_site(self.root / "other", **changes))
            with self.assertRaises(ValueError):
                Catalog(other, cat.out)
        for docs in (
            [doc, doc],
            [doc, dict(doc, site="other", map_id="v2")],
            [dict(doc, axis="y_up")],
            [dict(doc, units="mm")],
        ):
            with self.subTest(docs=docs), self.assertRaises(ValueError):
                poi.publish(docs)

    def test_lookup_returns_all_namesakes_and_never_a_motion_destination(self):
        cat = Catalog(self.dataset())
        east = cat.save(item(mark(1), mark(3), status="reviewed"))
        other = Catalog(Dataset(make_site(self.root / "other", site="hall-b")))
        west = other.save(item(mark(1), mark(3), status="reviewed", region="西区"))
        cat.save(item(mark(1), mark(3), status="draft"))
        cat.save(item(mark(1), mark(3), status="archived"))
        result = poi.publish([cat.read(), other.read()])
        self.assertIsNone(result["navigation_goal"])
        self.assertEqual(len(result["objects"]), 2)
        matched = poi.lookup(result["objects"], " wAt Er ")
        self.assertEqual(
            {x["id"] for x in matched["matches"]}, {"hall/" + east["id"], "hall-b/" + west["id"]}
        )
        self.assertIsNone(matched["navigation_goal"])
        for obj in result["objects"]:
            self.assertNotIn("views", obj)
            self.assertIsNone(obj["navigation_goal"])
        self.assertEqual(len(poi.lookup(cat.read()["objects"], "饮水机")["matches"]), 1)
        self.assertEqual(len(poi.lookup(result["objects"], "东区 饮水机")["matches"]), 1)
        self.assertFalse(poi.lookup(result["objects"], " ")["matches"])
        cat.save(dict(east, status="archived"))
        self.assertFalse(poi.publish([cat.read()])["objects"])

    def test_publish_recounts_independent_human_views_from_saved_json(self):
        cat = Catalog(self.dataset())
        cat.save(item(mark(1), mark(3, "corrected"), status="reviewed"))
        self.assertEqual(len(poi.publish([cat.read()])["objects"]), 1)
        for stale in (
            [mark(1, "imported"), mark(3, "imported")],
            [mark(1), mark(3, "projection")],
            [mark(1), mark(1, "corrected")],
            [mark(1), mark(3, "manual", "rejected")],
        ):
            doc = cat.read()
            doc["objects"][0]["views"] = stale
            with self.subTest(views=stale), self.assertRaises(ValueError):
                poi.publish([doc])

    def test_publish_rejects_inconsistent_reviewed_geometry(self):
        cat = Catalog(self.dataset())
        cat.save(item(mark(1), mark(3), status="reviewed"))
        for patch in (dict(surface_xyz_m=[1.0, 2.0, 3.0]), dict(fit=None), dict(fit={"used": 1})):
            doc = copy.deepcopy(cat.read())
            doc["objects"][0].update(patch)
            with self.subTest(patch=patch), self.assertRaises(ValueError):
                poi.publish([doc])


class PaintTests(SyntheticTest):
    def test_visibility_rejects_occlusion_bad_confidence_depth_jump_and_unknown_pixels(self):
        # A nearer real point on the centre ray occludes the wall even when its own depth fails.
        points = [
            TARGET,
            [0.0, 1.5, 1.0],
            WALL[1],
            WALL[2],
            [0.5, 2.0, 0.5],
            [0.0, -2.0, 1.0],
            [0.0, 9.0, 1.0],
            [1.5, 2.0, 0.5],
        ]
        confidence = np.full((6, 48, 64), 5.0, "f4")
        depth = np.full_like(confidence, 2.0)
        confidence[1, 20, 24] = 0.0
        depth[1, 20, 41] = 2.5
        depth[1, 32, 56] = np.nan
        ds = self.dataset(points=points, depth=depth, confidence=confidence)
        indices, pixels, gap, _ = paint.visible(ds, 2)
        np.testing.assert_array_equal(indices, [4])
        np.testing.assert_array_equal(pixels, [[40, 32]])
        np.testing.assert_allclose(gap, 0.0)

    def test_paint_preserves_xyz_and_reconstructs_pixel_frame_and_witness(self):
        ds = self.dataset()
        before = np.array(ds.xyz)
        metrics = paint.paint(ds, self.root / "out")
        self.assertEqual(metrics["eligible_frames"], 5)
        self.assertEqual(metrics["colored_points"], len(WALL))
        self.assertEqual(metrics["map_id"], "v1")
        np.testing.assert_array_equal(ds.xyz, before)
        with np.load(self.root / "out/photo_source.npz") as source:
            rows = source["lidar_row"]
            np.testing.assert_array_equal(rows, np.arange(len(WALL)))
            for i, row in enumerate(rows):
                f, witness = int(source["image_id"][i]), int(source["witness_frame"][i])
                self.assertTrue(ds.ok[f - 1] and ds.ok[witness - 1])
                self.assertGreaterEqual(abs(witness - f), 2)
                self.assertGreaterEqual(source["other_views"][i], 1)
                uv, _ = ds.project(f - 1, ds.xyz[row])
                np.testing.assert_array_equal(source["uv"][i], uv)
                with Image.open(ds.frame_path(f)) as img:
                    np.testing.assert_array_equal(source["rgb"][i], img.getpixel(tuple(uv.astype(int))))
                self.assertAlmostEqual(float(source["gap_m"][i]), 0.0)
            # Validate the actual PLY body against the sidecar, including its packed row stride.
            header, raw = (self.root / "out/photo_points.ply").read_bytes().split(b"end_header\n", 1)
            fields = {"float": "<f4", "int": "<i4", "uchar": "u1"}
            dtype = [
                (x[2], fields[x[1]])
                for x in (s.split() for s in header.decode().splitlines())
                if x[0] == "property"
            ]
            body = np.frombuffer(raw, dtype=dtype)
            np.testing.assert_array_equal(np.c_[body["x"], body["y"], body["z"]], before[rows])
            np.testing.assert_array_equal(np.c_[body["red"], body["green"], body["blue"]], source["rgb"])
            np.testing.assert_array_equal(np.c_[body["u"], body["v"]], source["uv"])
            for field in ("lidar_row", "image_id", "other_views"):
                np.testing.assert_array_equal(body[field], source[field])

    def test_consecutive_or_disagreeing_images_do_not_confirm_color(self):
        ds = self.dataset(
            colors=[(40, 40, 40)] * 2 + [(210, 210, 210)] * 4,
            eligible=[True, True, True, False, False, False],
        )
        result = paint.paint(ds, self.root / "out")
        self.assertEqual(result["candidate_points"], len(WALL))
        self.assertEqual(result["colored_points"], 0)
        with np.load(self.root / "out/photo_source.npz") as source:
            self.assertEqual(source["lidar_row"].size, 0)

    def test_no_eligible_frames(self):
        ds = self.dataset(eligible=[False] * 6)
        with self.assertRaises(ValueError):
            paint.paint(ds, self.root / "out")


if __name__ == "__main__":
    unittest.main()
