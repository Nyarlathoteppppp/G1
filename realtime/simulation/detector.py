"""Stand-in for the open-vocabulary detector in the closed-loop simulation.

The boxes come from the true scene, so this says nothing about how well a network sees. It exists to test what the
rest of the system does with late answers, missed things and wrong names. Two kinds of errors are built in: a thing
that is far away may be missed, and it may look like another thing until the robot stands next to it.
"""
from __future__ import annotations

import time
import zlib
from dataclasses import dataclass, field

import numpy as np

from realtime.semantic_memory.depth import ViewConfig, level_rotation
from realtime.vision.open_vocabulary import COLUMNS, EMBED, Detections

BACKGROUND = ("wall", "floor", "ceiling", "pit", "")


@dataclass
class DetectorConfig:
    latency: tuple = (0.5, 0.05)     # exposure to answer: mean, standard deviation [s]
    miss: float = 0.15               # share of the pictures in which a thing is not reported
    spread: float = 0.35             # variation of the vector between two pictures of the same thing
    looks_like: dict = field(default_factory=dict)       # {thing: other thing} it is confused with from afar
    near_px: int = 110               # height in the picture from which on it is no longer confused
    min_px: int = 12                 # smaller things are not reported


def word_vector(name: str) -> np.ndarray:
    """A fixed random direction per name. Different names are almost at right angles."""
    v = np.random.default_rng(zlib.crc32(name.encode())).normal(size=EMBED)
    return (v / np.linalg.norm(v)).astype(np.float32)


class SimDetector:
    """Same interface as `vision.open_vocabulary.RemoteDetector`, in simulated time."""

    scale, shift = 4.5, -0.87        # equal names score about 0.6, different names 0.02

    def __init__(self, config: DetectorConfig | None = None, seed: int = 0, view: ViewConfig | None = None):
        self.cfg, self.rng, self.view = config or DetectorConfig(), np.random.default_rng(seed), view or ViewConfig(patch=16)
        self.sim = None
        self._ready: tuple | None = None
        self._due = -np.inf
        v = self.view
        f = 0.5 * v.width / np.tan(np.deg2rad(v.hfov_deg) / 2)
        self.step = 4
        x, y = np.meshgrid(np.arange(self.step / 2, v.width, self.step), np.arange(self.step / 2, v.height, self.step))
        r = np.stack([(x - v.width / 2) / f, (y - v.height / 2) / f, np.ones_like(x)], -1).reshape(-1, 3)
        self._rays, self._shape, self._u, self._v = r / np.linalg.norm(r, axis=1, keepdims=True), x.shape, x.ravel(), y.ravel()

    def attach(self, sim) -> "SimDetector":
        self.sim = sim
        return self

    @property
    def busy(self) -> bool:
        return self._ready is not None

    def submit(self, image: np.ndarray, t: float, phrases: list[str]) -> bool:
        sim, c = self.sim, self.cfg
        if sim.fault("detector_loss"):
            return False
        R, p = sim.history.at(np.array([t]))
        X = sim.camera.model.T_imu_cam
        Rc = R[0] @ X[:3, :3]
        level = level_rotation(Rc, self.view.level)
        seen = image.any(2)[self._v.astype(int), self._u.astype(int)]        # the canvas is black where the real camera sees nothing
        _, prim, _ = sim.scene.cast((R[0] @ X[:3, 3] + p[0]).astype(np.float32)[None], (self._rays @ (Rc @ level).T).astype(np.float32), 12.0)
        labels = [i.label for i in sim.world.items] + ["person"] * len(sim.walker_ids)
        parts: dict[tuple, list] = {}
        for k in np.unique(prim[(prim >= 0) & seen]):
            if labels[k] in BACKGROUND:
                continue
            key = (labels[k], self._thing(sim.world.items, k))               # a table consists of several items
            parts.setdefault(key, []).append((prim == k) & seen)
        boxes, vectors, names = [], [], []
        for (name, _), masks in parts.items():
            m = np.any(masks, axis=0)
            b = np.array([self._u[m].min(), self._v[m].min(), self._u[m].max(), self._v[m].max()]) + np.array([-1, -1, 1, 1]) * self.step / 2
            tall = b[3] - b[1]
            if min(b[2] - b[0], tall) < c.min_px or self.rng.random() < c.miss:
                continue
            v = word_vector(name)
            if name in c.looks_like and tall < c.near_px:
                v = 0.55 * v + word_vector(c.looks_like[name])
            v = v / np.linalg.norm(v)
            v = v + c.spread * self.rng.normal(size=EMBED) / np.sqrt(EMBED)
            boxes.append(b), vectors.append(v / np.linalg.norm(v)), names.append(name)
        n = len(boxes)
        d = Detections(np.array(boxes, np.float32).reshape(-1, 4), np.full(n, 0.5, np.float32), np.array(vectors, np.float32).reshape(-1, EMBED),
                       np.full(n, self.shift, np.float32), np.full(n, self.scale, np.float32))
        self._ready = (t, d, {q: word_vector(q) for q in phrases})
        self._due = sim.robot.t + max(0.02, float(self.rng.normal(*c.latency)))
        return True

    @staticmethod
    def _thing(items, k: int) -> int:
        """Items with one label that touch each other are one thing. Returns its first item."""
        if k >= len(items):
            return k
        group, todo = {k}, [k]
        while todo:
            a = items[todo.pop()]
            for j, b in enumerate(items):
                if j not in group and b.label == a.label:
                    half = [np.array([i.size[0], i.size[1]]) / 2 if i.shape == "box" else np.full(2, i.size[0]) for i in (a, b)]
                    if (np.abs(np.array(a.center[:2]) - np.array(b.center[:2])) <= half[0] + half[1] + 0.02).all():
                        group.add(j), todo.append(j)
        return min(group)

    def poll(self):
        if self._ready is None or self.sim.robot.t < self._due:
            return None
        out, self._ready = self._ready, None
        return None if self.sim.fault("detector_loss") else out


class ColorModel:
    """`realtime.vision.worker` model that finds the things of a simulated scene by their colour. With it the real processes
    can be tried without the weights of a network. Things of similar colour are confused, like in life."""

    def __init__(self, scene: str = "office", delay: float = 0.3, min_px: int = 60):
        from .world import SCENES

        self.delay, self.min_px, seen = delay, min_px, {}
        for i in SCENES[scene]().items:
            if i.label not in BACKGROUND:
                seen.setdefault(i.label, np.sqrt(np.add(i.color_a, i.color_b)[::-1]))      # the pictures are gamma-corrected
        self.labels, chroma = list(seen), np.array([c[:2] / c.sum() for c in seen.values()])
        d = np.linalg.norm(np.stack(np.mgrid[0:256, 0:256], -1)[:, :, None] / 255.0 - chroma, axis=3)
        self.table = np.where(d.min(2) < 0.04, d.argmin(2) + 1, 0).astype(np.uint8)        # share of blue, share of green -> label

    def __call__(self, image: np.ndarray, header: dict) -> tuple[np.ndarray, dict]:
        import cv2

        start, x, rows = time.monotonic(), image.astype(np.int32), []
        total = np.maximum(x.sum(2), 1)
        which = self.table[x[:, :, 0] * 255 // total, x[:, :, 1] * 255 // total] * (total > 60)
        phrases = [str(p) for p in header.get("texts", [])]
        for k, name in enumerate(self.labels):
            n, _, stats, _ = cv2.connectedComponentsWithStats((which == k + 1).astype(np.uint8), connectivity=8)
            for bx, by, w, h, area in stats[1:n]:
                if area >= self.min_px:
                    rows.append([bx, by, bx + w, by + h, 0.5, SimDetector.shift, SimDetector.scale, *word_vector(name)])
        texts = [[0.0] * 7 + word_vector(p).tolist() for p in phrases]
        time.sleep(max(0.0, self.delay - (time.monotonic() - start)))
        return np.array(texts + sorted(rows, key=lambda r: (r[0] - r[2]) * (r[3] - r[1]))[:32], np.float32).reshape(-1, COLUMNS), {"texts": phrases}


class InlineDetector:
    """A real network on the rendered pictures. It runs at once, its answer is handed over after the simulated latency."""

    def __init__(self, net, latency: tuple = (0.5, 0.05), seed: int = 0):
        self.net, self.latency, self.rng = net, latency, np.random.default_rng(seed)
        self.sim, self._ready, self._due, self._texts = None, None, -np.inf, {}
        self.keep: list = []

    def attach(self, sim) -> "InlineDetector":
        self.sim = sim
        return self

    @property
    def busy(self) -> bool:
        return self._ready is not None

    def submit(self, image: np.ndarray, t: float, phrases: list[str]) -> bool:
        if self.sim.fault("detector_loss"):
            return False
        new = [p for p in phrases if p not in self._texts]
        if new:
            self._texts.update(zip(new, self.net.texts(new)))
        self._ready = (t, self.net.detect(image), {p: self._texts[p] for p in phrases})
        self._due = self.sim.robot.t + max(0.02, float(self.rng.normal(*self.latency)))
        self.keep = [(t, image.copy(), self._ready[1])] + self.keep[:7]
        return True

    poll = SimDetector.poll
