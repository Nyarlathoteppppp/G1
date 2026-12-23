"""Map-coordinate data adapters for prealigned backprojections and metric depth."""

import csv
import io
import json
from functools import cached_property
from pathlib import Path

import numpy as np
from PIL import Image
from scipy.spatial import cKDTree


def read_json(path):
    return json.loads(Path(path).read_text(encoding="utf-8"))


def load(path):
    return np.load(path, mmap_mode="r", allow_pickle=False)


class Dataset:
    def __init__(self, config):
        config = Path(config).absolute()
        self.base = config.parent
        cfg = self.cfg = read_json(config)
        self.out = self.path("output")
        self.root = self.path("frames")
        self.xyz = load(self.path("lidar"))[:, :3]
        self.support = load(self.path("support"))[:, 1] if "support" in cfg else None
        with np.load(self.path("poses")) as a:
            self.c = a["poses_c2w"]
            self.k = a["intrinsics"]
            self.ok = a["paint_eligible"].astype(bool)
            self.mapping = a["optimized_to_mobile"] if "scene_ply" in cfg else None
        self.n = len(self.c)
        self.centres = self.c[:, :3, 3]
        self.rot = self.c[:, :3, :3]
        if self.k.shape != (self.n, 3, 3) or self.ok.shape != (self.n,):
            raise ValueError("相机帧数、内参或可用帧标记不匹配")
        self.first = int(cfg.get("initial_frame", next((j + 1 for j in range(self.n) if self.ok[j]), 1)))
        with Image.open(self.frame_path(self.first)) as im:
            self.w, self.h = im.size
        self.regions = [cfg.get("region", "")] * self.n
        self.ratios = [None] * self.n
        if "camera_csv" in cfg:
            with self.path("camera_csv").open(encoding="utf-8-sig") as f:
                for r in csv.DictReader(f):
                    j = int(r["frame"]) - 1
                    self.regions[j] = r["region"]
                    if int(r["support_n"]):
                        self.ratios[j] = int(r["support_10"]) / int(r["support_n"])
        self.conf = None
        if self.mapping is not None:
            self.step = int(cfg["stride"])
            self.ply = self._load_ply()
            self.conf = self.ply["q"]
            self.dh, self.dw = self.ply.shape[1:3]
        else:
            self.step = 1
            self.depth = load(self.path("depth"))
            self.dh, self.dw = self.h, self.w
            if self.depth.shape != (self.n, self.h, self.w):
                raise ValueError("depth.npy 必须为每张照片提供一张同尺寸的米制轴向深度图")
            if "confidence" in cfg:
                self.conf = load(self.path("confidence"))
                if self.conf.shape != self.depth.shape:
                    raise ValueError("confidence.npy 与 depth.npy 不对应")
        self.inv_k = np.linalg.inv(self.k)
        self.radius = float(cfg.get("support_radius_m", 0.20))
        self.tol = float(cfg.get("surface_tolerance_m", 0.06))
        self.jump = float(cfg.get("jump_m", 0.12))
        self.qmin = float(cfg.get("min_confidence", 0.0))
        self.review_views = int(cfg.get("review_views", 8))

    def path(self, key):
        return self.base / self.cfg[key]

    def frame_path(self, frame):
        if type(frame) is not int or frame < 1 or frame > self.n:
            raise ValueError(f"帧号须在 1 到 {self.n} 之间")
        return self.root / f"{frame:04d}.jpg"

    def _load_ply(self):
        # Optional raster-ordered PLY export. The pixel stride is supplied by the site.
        dtype = np.dtype([("xyz", "<f4", 3), ("rgb", "u1", 3), ("q", "<f4")])
        path = self.path("scene_ply")
        with path.open("rb") as source:
            for line in source:
                if line.strip() == b"end_header":
                    offset = source.tell()
                    break
            else:
                raise ValueError("没有找到有序 PLY 数据")
        return np.memmap(path, dtype=dtype, offset=offset, mode="r").reshape(
            self.n, self.h // self.step, self.w // self.step
        )

    @cached_property
    def tree(self):
        return cKDTree(self.xyz)

    def patch(self, i, uv, half=2):
        x, y = np.rint(np.asarray(uv) / self.step).astype(int)
        xs = slice(max(0, x - half), min(self.dw, x + half + 1))
        ys = slice(max(0, y - half), min(self.dh, y + half + 1))
        if self.mapping is not None:
            m = self.mapping[i]
            pos = self.ply[i, ys, xs]["xyz"] @ m[:3, :3].T + m[:3, 3]
        else:
            d = self.depth[i, ys, xs]
            vv, uu = np.mgrid[ys, xs]
            rays = np.stack((uu, vv, np.ones_like(uu)), axis=2) @ self.inv_k[i].T
            pos = (rays * d[:, :, None]) @ self.rot[i].T + self.centres[i]
        z = (pos - self.centres[i]) @ self.rot[i, :, 2]
        valid = np.isfinite(z) & (z > 0)
        if not valid.any():
            raise ValueError(f"第 {i + 1} 帧这个位置没有可用深度")
        quality = None if self.conf is None else float(np.median(self.conf[i, ys, xs][valid]))
        zz = z[valid]
        return np.median(pos[valid], axis=0), float(np.median(zz)), float(np.ptp(zz)), quality

    def project(self, i, points):
        p = (points - self.centres[i]) @ self.rot[i] @ self.k[i].T
        with np.errstate(divide="ignore", invalid="ignore"):
            return p[..., :2] / p[..., 2:], p[..., 2]

    @cached_property
    def bounds(self):
        lo = self.xyz[:, :2].min(0) - 0.25
        hi = self.xyz[:, :2].max(0) + 0.25
        return [*lo.tolist(), *hi.tolist()]

    @cached_property
    def top_png(self):
        # Render only static measured occupancy evidence, no invented free space.
        x0, y0, x1, y1 = self.bounds
        s = 1500 / max(x1 - x0, y1 - y0)
        w, h = round(s * (x1 - x0)), round(s * (y1 - y0))
        x, y, z = self.xyz.T
        use = (z > 0.08) & (z < 2.35)
        hist = np.histogram2d(y[use], x[use], bins=(h, w), range=((y0, y1), (x0, x1)))[0][::-1]
        tone = np.minimum(1, np.log1p(hist) / np.log(18))
        rgb = np.array([15, 32, 43]) + tone[:, :, None] * [117, 187, 174]
        buf = io.BytesIO()
        Image.fromarray(rgb.astype("uint8")).save(buf, format="PNG")
        return buf.getvalue()

    def describe(self):
        frames = [
            dict(
                frame=i + 1,
                region=self.regions[i],
                eligible=bool(self.ok[i]),
                support=self.ratios[i],
                camera=self.centres[i].tolist(),
            )
            for i in range(self.n)
        ]
        return dict(
            site=self.cfg["site"],
            title=self.cfg["title"],
            map_id=self.cfg["map_id"],
            width=self.w,
            height=self.h,
            bounds=self.bounds,
            frames=frames,
            initial_frame=self.first,
        )
