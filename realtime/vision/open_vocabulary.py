"""Open-vocabulary object detection that can be asked later.

OWLv2 proposes boxes without knowing what is looked for and describes each box with a vector that is comparable to a
text vector. The robot stores the vectors with a position in the map, so a question asked in words tomorrow needs one
pass of the small text encoder and no image. Weights: google/owlv2-base-patch16-ensemble (Apache-2.0), not part of
this repository. The network runs in the process of a `ModelWorker`, and only that process needs PyTorch and Transformers.
The mapping process talks to it through `RemoteDetector`.
"""
from __future__ import annotations

import sys
import time
from dataclasses import dataclass

import cv2
import numpy as np

EMBED = 512
COLUMNS = 7 + EMBED      # of the packed array: x0 y0 x1 y1 [px], objectness, shift, scale, vector
MEAN = np.array([0.48145466, 0.4578275, 0.40821073], np.float32)
STD = np.array([0.26862954, 0.26130258, 0.27577711], np.float32)


@dataclass
class Detections:
    """`score(text)` = sigmoid((vector . text + shift) * scale) reproduces the detector for any later text."""
    boxes: np.ndarray                # (N, 4) x0 y0 x1 y1 [px]
    objectness: np.ndarray           # (N,) 0..1, "this is a thing"
    vectors: np.ndarray              # (N, D) unit length
    shift: np.ndarray                # (N,)
    scale: np.ndarray                # (N,)

    def __len__(self) -> int:
        return len(self.boxes)

    def pack(self) -> np.ndarray:
        return np.column_stack([self.boxes, self.objectness, self.shift, self.scale, self.vectors]).astype(np.float32)

    @classmethod
    def unpack(cls, a: np.ndarray) -> "Detections":
        return cls(a[:, :4], a[:, 4], a[:, 7:], a[:, 5], a[:, 6])

    def scores(self, texts: np.ndarray) -> np.ndarray:
        """(N, Q) probabilities for unit text vectors (Q, D)."""
        return text_score(self.vectors, self.shift, self.scale, texts)


def text_score(vectors: np.ndarray, shift: np.ndarray, scale: np.ndarray, texts: np.ndarray) -> np.ndarray:
    x = (vectors @ np.atleast_2d(texts).T + shift[:, None]) * scale[:, None]
    return 1.0 / (1.0 + np.exp(-np.clip(x, -40, 40)))


def suppress(boxes: np.ndarray, scores: np.ndarray, iou: float, limit: int) -> np.ndarray:
    """Greedy non-maximum suppression; indices of the boxes that stay, best first."""
    order, keep = np.argsort(-scores), []
    area = np.maximum(boxes[:, 2] - boxes[:, 0], 0) * np.maximum(boxes[:, 3] - boxes[:, 1], 0)
    while len(order) and len(keep) < limit:
        i, order = order[0], order[1:]
        keep.append(i)
        lo, hi = np.maximum(boxes[i, :2], boxes[order, :2]), np.minimum(boxes[i, 2:], boxes[order, 2:])
        inter = np.prod(np.maximum(hi - lo, 0), axis=1)
        order = order[inter <= iou * (area[i] + area[order] - inter)]
    return np.array(keep, int)


class Owlv2:
    def __init__(self, weights: str, threads: int = 2, bf16: bool = True, top: int = 32, min_objectness: float = 0.05, iou: float = 0.5):
        import torch
        from transformers import AutoTokenizer, Owlv2ForObjectDetection

        torch.set_num_threads(threads)
        self.torch, self.top, self.min_objectness, self.iou = torch, top, min_objectness, iou
        self.device = "cuda" if torch.cuda.is_available() else "cpu"
        self.dtype = torch.float16 if self.device == "cuda" else torch.bfloat16 if bf16 else torch.float32
        self.model = Owlv2ForObjectDetection.from_pretrained(weights, dtype=torch.float32).eval().to(self.device)
        self.tokenizer = AutoTokenizer.from_pretrained(weights)
        self.size = self.model.config.vision_config.image_size

    def texts(self, phrases: list[str]) -> np.ndarray:
        """(Q, 512) unit vectors. The model was trained with short English noun phrases."""
        t = self.torch
        x = self.tokenizer(phrases, padding="max_length", truncation=True, max_length=16, return_tensors="pt").to(self.device)
        with t.inference_mode():
            f = self.model.owlv2.get_text_features(**x)
        f = getattr(f, "pooler_output", f)
        return t.nn.functional.normalize(f.float(), dim=-1).cpu().numpy()

    def pixels(self, bgr: np.ndarray) -> np.ndarray:
        """Grey padding to a square at the bottom and the right, like the published preprocessing."""
        h, w = bgr.shape[:2]
        n = max(h, w)
        scale = self.size / n
        small = cv2.resize(bgr, (round(w * scale), round(h * scale)), interpolation=cv2.INTER_AREA if scale < 1 else cv2.INTER_LINEAR)
        x = np.full((self.size, self.size, 3), 0.5, np.float32)
        x[:small.shape[0], :small.shape[1]] = small[:, :, ::-1].astype(np.float32) / 255.0
        return ((x - MEAN) / STD).transpose(2, 0, 1)[None]

    def detect(self, bgr: np.ndarray) -> Detections:
        t, m = self.torch, self.model
        x = t.from_numpy(self.pixels(bgr)).to(self.device)
        with t.inference_mode(), t.autocast(self.device, dtype=self.dtype, enabled=self.dtype is not t.float32):
            grid = m.image_embedder(pixel_values=x)
            grid = grid[0] if isinstance(grid, tuple) else grid
            f = grid.reshape(1, -1, grid.shape[-1])
            objectness = m.objectness_predictor(f)[0].float().sigmoid()
            boxes = m.box_predictor(f, grid)[0].float()
            head = m.class_head
            k = t.topk(objectness, min(300, len(objectness))).indices
            g = f[0, k]
            v = t.nn.functional.normalize(head.dense0(g).float(), dim=-1)
            shift, scale = head.logit_shift(g).float()[:, 0], (head.elu(head.logit_scale(g)) + 1).float()[:, 0]
        boxes, objectness, v, shift, scale = (a.cpu().numpy() for a in (boxes[k], objectness[k], v, shift, scale))
        n = max(bgr.shape[:2])
        xy = np.column_stack([boxes[:, :2] - boxes[:, 2:] / 2, boxes[:, :2] + boxes[:, 2:] / 2]) * n
        xy[:, ::2], xy[:, 1::2] = np.clip(xy[:, ::2], 0, bgr.shape[1]), np.clip(xy[:, 1::2], 0, bgr.shape[0])
        good = np.flatnonzero((objectness >= self.min_objectness) & (np.minimum(xy[:, 2] - xy[:, 0], xy[:, 3] - xy[:, 1]) > 4))
        good = good[suppress(xy[good], objectness[good], self.iou, self.top)]
        return Detections(xy[good], objectness[good], v[good], shift[good], scale[good])


class DetectorModel:
    """`realtime.vision.worker` model. In: BGR image. Out: packed detections, preceded by one row per phrase in the
    request (`texts`) that holds its vector. The vectors of phrases are remembered, so repeating them costs nothing."""

    def __init__(self, **options):
        self.net = Owlv2(**options)
        self._texts: dict[str, np.ndarray] = {}
        self.net.detect(np.zeros((480, 640, 3), np.uint8))

    def __call__(self, image: np.ndarray, header: dict) -> tuple[np.ndarray, dict]:
        phrases = [str(p) for p in header.get("texts", [])]
        new = [p for p in phrases if p not in self._texts]
        if new:
            self._texts.update(zip(new, self.net.texts(new)))
        rows = np.zeros((len(phrases), COLUMNS), np.float32)
        for r, p in zip(rows, phrases):
            r[7:] = self._texts[p]
        found = self.net.detect(image)
        return np.vstack([rows, found.pack()]), {"texts": phrases}


class RemoteDetector:
    """The detector in a process of its own, as `runtime.search.Semantics` uses it. It gets one picture at a time and may
    take seconds for it; when it hangs or dies it is replaced, and the picture is lost."""

    def __init__(self, args: dict, python: str = sys.executable, factory: str = "realtime.vision.open_vocabulary:DetectorModel",
                 threads: int = 2, max_age: float = 20.0):
        from .worker import ModelWorker, WorkerConfig

        self.worker = ModelWorker(WorkerConfig("detector", factory, args, python, timeout=max_age, start_timeout=300.0, max_age=max_age, threads=threads))
        self.worker.start()
        self._sent: tuple[float, int] | None = None

    @property
    def busy(self) -> bool:
        w = self.worker
        if self._sent is not None and (w.restarts != self._sent[1] or time.monotonic() - self._sent[0] > w.cfg.max_age):
            self._sent = None
        return self._sent is not None or w.state != "ready"

    def submit(self, image: np.ndarray, t: float, phrases: list[str]) -> bool:
        """`t`: host time of the exposure."""
        if self.busy or not self.worker.submit(image, t, texts=phrases):
            return False
        self._sent = (time.monotonic(), self.worker.restarts)
        return True

    def poll(self) -> tuple[float, Detections, dict[str, np.ndarray]] | None:
        r = self.worker.poll()
        if r is None:
            return None
        self._sent, n = None, len(r.info["texts"])
        return r.t_obs, Detections.unpack(r.data[n:]), {p: v[7:] for p, v in zip(r.info["texts"], r.data[:n])}

    def close(self) -> None:
        self.worker.close()
