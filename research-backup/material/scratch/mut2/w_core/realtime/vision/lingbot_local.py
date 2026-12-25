"""LingBot-Navi local planner behind the interface of the real-time system.

The released model looks at up to six images and a route and predicts ten waypoints, about 0.25 m apart. This
module rebuilds its input contract without PIL, Transformers or a fixed step counter, feeds it real exposure
times and poses, encodes every image once, and returns a `StampedPath` that the navigator treats as a
suggestion only: the model gets no range data and does not check collisions.

Model code and weights: Robbyant/lingbot-navi (Apache-2.0; the vision tower derives from Qwen3.5-4B, Apache-2.0).
The input rules below follow `lingbot_navi/local_planner/{api,route,history,vision}.py` at commit 3036732. Neither
the package nor the weights are part of this repository.
"""
from __future__ import annotations

import math
import time
from collections import deque
from dataclasses import dataclass, field, replace
from pathlib import Path

import cv2
from realtime import _core
import numpy as np

from realtime.geometry import inv, make, rot, transform, yaw_of
from realtime.navigation.reanchor import StampedPath
from realtime.sensors.types import CameraModel

PATCH, MERGE = 16, 2
CELL = PATCH * MERGE                 # one visual token covers 32 x 32 pixels
VISION_WIDTH = 2560
ROUTE_POINTS, HORIZON, MAX_IMAGES = 16, 10, 6
LEFT, RIGHT, FORWARD = 0, 1, 2       # action classes of the model, not the Habitat action ids
# Optical frame (x right, y down, z forward) in a camera frame with x forward, y left, z up.
R_FLU_OPTICAL = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])


@dataclass
class LingBotLocalConfig:
    width: int = 640                 # virtual camera, multiples of 32; 640 x 480 with 90 degrees is the released evaluation setup
    height: int = 480
    hfov_deg: float = 90.0
    view: str = "level"              # "level": no pitch, no roll; "pitched": roll removed, pitch kept; "raw": image and pose as they are
    route_behind: float = 0.5        # part of the route the model was trained to see [m]
    route_ahead: float = 4.0
    keyframe_distance: float = 0.5   # [m]
    keyframe_rotation: float = 30.0  # [deg]
    keyframes: int = 4
    reference_period: float = 0.6    # the reference image is renewed after this time [s]; three steps in the released code
    age_scale: float = 1.0           # multiplies the image ages given to the model
    max_gap: float = 3.0             # history is dropped after a longer pause [s]
    max_jump: float = 1.0            # or when the odometry moved further between two images [m]
    arrival_threshold: float = 0.5


@dataclass
class LocalModelOutput:
    path: StampedPath                # body path, x forward, y left, body frame at t_obs
    points_view: np.ndarray          # (10, 3) raw waypoints, virtual camera frame, x forward, y left, z up
    actions: np.ndarray              # (10, 3) probabilities: turn left, turn right, move forward
    arrival: np.ndarray              # (10,) probability of being at the end of the route after each slot
    arrived: bool
    image_ages: list                 # seconds before t_obs, one per image the model saw
    valid_view: float                # fraction of the virtual image covered by the real camera
    ms: dict = field(default_factory=dict)


# ---- images ---------------------------------------------------------------------------------------
def view_intrinsics(cfg: LingBotLocalConfig) -> np.ndarray:
    f = 0.5 * cfg.width / math.tan(math.radians(cfg.hfov_deg) / 2)
    return np.array([[f, 0, (cfg.width - 1) / 2], [0, f, (cfg.height - 1) / 2], [0, 0, 1]])


def view_rotation(R_odom_cam: np.ndarray, keep_pitch: bool) -> np.ndarray:
    """Orientation (x forward, y left, z up) of the virtual camera that replaces a real one."""
    f = R_odom_cam[:, 2]
    pitch = -math.asin(float(np.clip(f[2], -1, 1))) if keep_pitch else 0.0
    return rot("z", math.atan2(f[1], f[0])) @ rot("y", pitch)


def _project(cam: CameraModel, rays: np.ndarray) -> np.ndarray:
    K, D = np.asarray(cam.K, float), np.ravel(cam.D).astype(float)
    p = rays.reshape(-1, 1, 3).astype(np.float64)
    if cam.model == "equidistant":
        uv, _ = cv2.fisheye.projectPoints(p, np.zeros(3), np.zeros(3), K, D[:4])
    else:
        uv, _ = cv2.projectPoints(p, np.zeros(3), np.zeros(3), K, D if cam.model == "radtan" else None)
    return uv.reshape(-1, 2)


def _reduced(image: np.ndarray, cam: CameraModel, K_view: np.ndarray) -> tuple[np.ndarray, CameraModel]:
    """Averages pixels when the camera has at least twice the resolution of the view; plain interpolation would alias."""
    n = int(cam.K[0][0] / K_view[0, 0])
    if n < 2:
        return image, cam
    w, h = cam.width // n, cam.height // n
    small = cv2.resize(image[:h * n, :w * n], (w, h), interpolation=cv2.INTER_AREA)
    K = np.array(cam.K, float)
    K[:2, :2] /= n
    K[:2, 2] = (K[:2, 2] + 0.5) / n - 0.5
    return small, replace(cam, width=w, height=h, K=K)


def virtual_view(image: np.ndarray, cam: CameraModel, R_cam_view: np.ndarray, K_view: np.ndarray,
                 size: tuple[int, int]) -> tuple[np.ndarray, float]:
    """Image of a rotated pinhole camera at the same position. Parts the real camera does not see stay black.
    `R_cam_view` maps optical directions of the virtual camera to the real one. Returns (image, valid fraction)."""
    w, h = size
    image, cam = _reduced(image, cam, K_view)
    K = np.asarray(cam.K, float)
    corners = np.array([[0, 0, 1], [w - 1, 0, 1], [0, h - 1, 1], [w - 1, h - 1, 1.0]])
    front = ((corners @ np.linalg.inv(K_view).T @ R_cam_view.T)[:, 2] > 0.05).all()
    if cam.model == "pinhole" and front:
        H = K @ R_cam_view @ np.linalg.inv(K_view)
        out = cv2.warpPerspective(image, H, (w, h), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP)
        step = 8
        v, u = np.mgrid[0:h:step, 0:w:step]
        q = np.column_stack([u.ravel(), v.ravel(), np.ones(u.size)]) @ H.T
        uv = q[:, :2] / q[:, 2:]
        ok = (uv >= 0).all(1) & (uv[:, 0] <= cam.width - 1) & (uv[:, 1] <= cam.height - 1)
        return out, float(ok.mean())
    # Distorted cameras: exact projection on a coarse grid, bilinear in between (error below 0.05 px).
    step = 8
    v, u = np.mgrid[0:h + step:step, 0:w + step:step]
    rays = np.column_stack([u.ravel(), v.ravel(), np.ones(u.size)]) @ np.linalg.inv(K_view).T @ R_cam_view.T
    # Distortion polynomials fold back outside the calibrated field, so rays beyond the image corners are cut.
    edge = np.array([[[0, 0]], [[cam.width - 1, 0]], [[0, cam.height - 1]], [[cam.width - 1, cam.height - 1]]], float)
    D = np.ravel(cam.D).astype(float)
    if cam.model == "equidistant":
        n = cv2.fisheye.undistortPoints(edge, K, D[:4]).reshape(-1, 2)
    else:
        n = cv2.undistortPoints(edge, K, D if cam.model == "radtan" else None).reshape(-1, 2)
    limit = 1.05 * math.atan(float(np.linalg.norm(n, axis=1).max()))
    angle = np.arctan2(np.linalg.norm(rays[:, :2], axis=1), rays[:, 2])
    ok = angle < min(limit, math.radians(89))
    uv = np.full((len(rays), 2), -1e4)
    uv[ok] = _project(cam, rays[ok])
    m = uv.reshape(*u.shape, 2).astype(np.float32)
    fv, fu = np.mgrid[0:h, 0:w].astype(np.float32) / step
    m = cv2.remap(m, fu, fv, cv2.INTER_LINEAR)
    inside = (m[..., 0] >= 0) & (m[..., 0] <= cam.width - 1) & (m[..., 1] >= 0) & (m[..., 1] <= cam.height - 1)
    return cv2.remap(image, m, None, cv2.INTER_LINEAR), float(inside.mean())


def patches(bgr: np.ndarray) -> np.ndarray:
    """Qwen still-image layout: (h/16 * w/16, 1536) float32, 2 x 2 merge blocks in reading order, the frame doubled in time."""
    h, w = bgr.shape[:2]
    if h % CELL or w % CELL:
        raise ValueError(f"image size {w}x{h} is not a multiple of {CELL}")
    x = np.ascontiguousarray(bgr[:, :, ::-1]).astype(np.float32)
    x = (x - 127.5) / 127.5
    gh, gw = h // CELL, w // CELL
    x = x.reshape(gh, MERGE, PATCH, gw, MERGE, PATCH, 3).transpose(0, 3, 1, 4, 6, 2, 5)
    x = x.reshape(gh * gw * MERGE * MERGE, 3, 1, PATCH * PATCH)
    return np.repeat(x, 2, axis=2).reshape(len(x), -1)


def token_metadata(h: int, w: int, age: float, roles) -> np.ndarray:
    """(tokens, 6): image position in [-1, 1], frame time relative to now (<= 0), history / reference / current flags."""
    gh, gw = h // CELL, w // CELL
    y, x = np.meshgrid((np.arange(gh, dtype=np.float32) + 0.5) / gh, (np.arange(gw, dtype=np.float32) + 0.5) / gw, indexing="ij")
    m = np.empty((gh * gw, 6), np.float32)
    m[:, 0], m[:, 1] = x.ravel() * 2 - 1, y.ravel() * 2 - 1
    m[:, 2], m[:, 3:] = age, roles
    return m


# ---- route and history ----------------------------------------------------------------------------
def route_window(route: np.ndarray, position: np.ndarray, R_world_ego: np.ndarray, behind: float = 0.5, ahead: float = 4.0,
                 count: int = ROUTE_POINTS) -> tuple[np.ndarray, dict]:
    """Part of the route around the robot, `count` points equally spaced in arc length, in the ego frame."""
    p = ((np.asarray(route, np.float64) - position) @ R_world_ego).astype(np.float32).astype(np.float64)
    keep = np.r_[True, np.linalg.norm(np.diff(p, axis=0), axis=1) > 1e-8]
    p = p[keep]
    seg = np.diff(p, axis=0)
    arc = np.r_[0.0, np.cumsum(np.linalg.norm(seg, axis=1))]
    if len(p) == 1:
        at, offset = 0.0, float(np.linalg.norm(p[0]))
    else:
        u = np.clip((-p[:-1] * seg).sum(1) / (seg * seg).sum(1), 0, 1)
        d = np.linalg.norm(p[:-1] + u[:, None] * seg, axis=1)
        k = int(np.argmin(d))
        at, offset = float(arc[k] + u[k] * (arc[k + 1] - arc[k])), float(d[k])
    s = np.linspace(max(0.0, at - behind), min(float(arc[-1]), at + ahead), count)
    out = np.stack([np.interp(s, arc, p[:, i]) for i in range(3)], -1).astype(np.float32)
    return out, {"offset": offset, "ahead": float(s[-1] - at), "behind": float(at - s[0])}


@dataclass
class _Frame:
    t: float
    position: np.ndarray
    R: np.ndarray
    feature: object


class ImageHistory:
    """Keyframes by motion, one reference image by time, and the current image."""

    def __init__(self, cfg: LingBotLocalConfig):
        self.cfg = cfg
        self.keyframes: deque[_Frame] = deque(maxlen=cfg.keyframes + 1)
        self.reference: _Frame | None = None
        self.last: _Frame | None = None

    def stale(self, t: float, position: np.ndarray) -> bool:
        if self.last is None:
            return False
        dt = t - self.last.t
        return dt <= 0 or dt > self.cfg.max_gap or np.linalg.norm(position - self.last.position) > self.cfg.max_jump

    def add(self, f: _Frame) -> tuple[list[_Frame], np.ndarray]:
        """Returns the frames the model has to see, oldest first, and their roles."""
        c, k = self.cfg, self.keyframes[-1] if self.keyframes else None
        if k is not None:
            angle = math.degrees(math.acos(float(np.clip((np.trace(k.R.T @ f.R) - 1) / 2, -1, 1))))
        if k is None or np.linalg.norm(f.position - k.position) + 1e-7 >= c.keyframe_distance or angle + 1e-6 >= c.keyframe_rotation:
            self.keyframes.append(f)
        if self.reference is None or f.t - self.reference.t >= c.reference_period - 1e-3:
            self.reference = f
        self.last = f
        past = [x for x in self.keyframes if x is not f][-c.keyframes:]
        frames = {id(x): x for x in (*past, self.reference, f)}
        frames = sorted(frames.values(), key=lambda x: x.t)
        roles = np.array([[any(x is y for y in past), x is self.reference, x is f] for x in frames], np.float32)
        return frames, roles


# ---- inference backends ---------------------------------------------------------------------------
class TorchBackend:
    """Released modules in PyTorch. `precision`: "bf16" is the released contract, "fp32" and "int8" (dynamic) are variants."""

    def __init__(self, weights: str, source: str, precision: str = "bf16", threads: int = 2, size: tuple[int, int] = (640, 480)):
        import torch

        from .export_onnx import load_modules

        torch.set_num_threads(threads)
        self.torch = torch
        self.vision, self.planner_head = load_modules(weights, source, size, precision)
        self.dtype = torch.float32 if precision != "bf16" else torch.bfloat16

    def encode(self, pixels: np.ndarray):
        with self.torch.inference_mode():
            return self.vision(self.torch.from_numpy(pixels).to(self.dtype)).float()

    def head(self, route: np.ndarray, features: list, metadata: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        t = self.torch
        with t.inference_mode():
            x = t.cat(features)[None]
            out = self.planner_head(t.from_numpy(route)[None], x, t.from_numpy(metadata)[None], t.zeros(x.shape[:2], dtype=t.bool))
        return tuple(o[0].float().numpy() for o in out)


def _slots(features: list, metadata: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Visual tokens, metadata and padding mask for the fixed number of image slots of the exported head."""
    n, total = len(metadata), MAX_IMAGES * len(features[0])
    x, m, pad = np.zeros((1, total, VISION_WIDTH), np.float32), np.zeros((1, total, 6), np.float32), np.ones((1, total), bool)
    x[0, :n], m[0, :n], pad[0, :n] = np.concatenate(features), metadata, False
    return x, m, pad


class OnnxBackend:
    """Graphs written by `export_onnx.py`; needs only NumPy and ONNX Runtime. The head graph has six image slots."""

    def __init__(self, vision: str, head: str, threads: int = 2, providers=("CPUExecutionProvider",)):
        import onnxruntime as ort

        o = ort.SessionOptions()
        o.intra_op_num_threads, o.inter_op_num_threads = threads, 1
        self.vision = ort.InferenceSession(vision, o, providers=list(providers))
        self.planner_head = ort.InferenceSession(head, o, providers=list(providers))

    @staticmethod
    def _as(session, index: int, a: np.ndarray) -> np.ndarray:
        return a.astype(np.float16) if session.get_inputs()[index].type == "tensor(float16)" else a

    def encode(self, pixels: np.ndarray) -> np.ndarray:
        return self.vision.run(None, {"pixel_values": self._as(self.vision, 0, pixels)})[0]

    def head(self, route: np.ndarray, features: list, metadata: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        x, m, pad = _slots(features, metadata)
        s = self.planner_head
        out = s.run(None, {"route": self._as(s, 0, route[None]), "visual_tokens": self._as(s, 1, x),
                           "visual_metadata": self._as(s, 2, m), "padding": pad})
        return tuple(o[0].astype(np.float32) for o in out)


class OpenVinoBackend:
    """Same graphs in OpenVINO, which uses AMX for BF16 on this processor. `hint` f32 or bf16."""

    def __init__(self, vision: str, head: str, threads: int, hint: str = "bf16"):
        import openvino as ov

        core = ov.Core()
        cfg = {"INFERENCE_NUM_THREADS": threads, "PERFORMANCE_HINT": "LATENCY", "INFERENCE_PRECISION_HINT": hint}
        self._v = core.compile_model(vision, "CPU", cfg)
        self._h = core.compile_model(head, "CPU", {**cfg, "INFERENCE_PRECISION_HINT": "f32"})

    def encode(self, pixels):
        return self._v([pixels])[0].copy()

    def head(self, route, features, metadata):
        x, m, pad = _slots(features, metadata)
        o = self._h([route[None], x, m, pad])
        return tuple(o[i][0].copy() for i in range(3))


def exported(directory: str, threads: int = 2):
    """The graphs that `export_onnx.py` has written, on the fastest engine that is installed: an NVIDIA GPU, OpenVINO, or ONNX Runtime."""
    def graph(part: str, *precisions: str) -> str:
        for p in precisions:
            if found := sorted(Path(directory).glob(f"{part}_*_{p}.onnx")):
                return str(found[0])
        raise FileNotFoundError(f"{directory} holds no graph of the {part}, see realtime/vision/export_onnx.py")
    try:
        from onnxruntime import get_available_providers

        gpu = "CUDAExecutionProvider" in get_available_providers()
    except ImportError:
        gpu = False
    if gpu:
        return OnnxBackend(graph("vision", "fp16", "fp32"), graph("head", "fp32"), threads, ("CUDAExecutionProvider", "CPUExecutionProvider"))
    files = graph("vision", "fp32"), graph("head", "fp32")
    try:
        import openvino  # noqa: F401
    except ImportError:
        return OnnxBackend(*files, threads)
    return OpenVinoBackend(*files, threads)


BACKENDS = {"onnx": OnnxBackend, "openvino": OpenVinoBackend, "torch": TorchBackend, "exported": exported}


# ---- planner --------------------------------------------------------------------------------------
def camera_to_body_path(points: np.ndarray, offset: np.ndarray) -> np.ndarray:
    """Moves a path of the camera to the body origin, assuming the body faces along the path.
    `points` (N, 2) are camera positions in the body frame at t_obs, `offset` is the camera position in the body."""
    q = np.vstack([offset, points])
    d = np.diff(q, axis=0)
    heading, h = np.zeros(len(d)), 0.0
    for i, s in enumerate(d):
        if np.linalg.norm(s) > 0.05:  # shorter steps are turns on the spot or noise
            h = math.atan2(s[1], s[0])
        heading[i] = h
    c, s = np.cos(heading), np.sin(heading)
    return points - np.column_stack([c * offset[0] - s * offset[1], s * offset[0] + c * offset[1]])


class LingBotLocalPlanner:
    """One image stream. `backend` provides `encode(pixels)` and `head(route, features, metadata)`."""

    def __init__(self, backend, camera: CameraModel, T_body_cam: np.ndarray, config: LingBotLocalConfig | None = None):
        self.backend, self.camera, self.T_body_cam = backend, camera, np.asarray(T_body_cam, float)
        self.cfg = config or LingBotLocalConfig()
        self.K = view_intrinsics(self.cfg)
        self.history = ImageHistory(self.cfg)
        self.goal_id: int | None = None

    def reset(self) -> None:
        self.history = ImageHistory(self.cfg)

    def predict(self, bgr: np.ndarray, t: float, T_odom_body: np.ndarray, route: np.ndarray, goal_id: int = 0, *,
                route_frame: str = "odom", T_odom_cam: np.ndarray | None = None) -> LocalModelOutput:
        """`t` is the middle of the exposure and `T_odom_body` the levelled body pose at that time. `T_odom_cam` is the full
        camera pose; without it, roll and pitch of the walking body are not removed from the image. `route` has two or
        three columns; heights are taken as "at camera height" when missing, which is what the model was trained on."""
        c = self.cfg
        clock = time.perf_counter
        t0 = clock()
        T_ob = np.asarray(T_odom_body, float)
        T_oc = T_ob @ self.T_body_cam if T_odom_cam is None else np.asarray(T_odom_cam, float)
        if not (math.isfinite(t) and np.isfinite(T_ob).all() and np.isfinite(T_oc).all()):
            raise ValueError("observation time and pose have to be finite")
        if goal_id != self.goal_id or self.history.stale(t, T_oc[:3, 3]):
            self.reset()
            self.goal_id = goal_id

        if c.view == "raw":
            view, valid, R = bgr, 1.0, T_oc[:3, :3] @ R_FLU_OPTICAL.T
        else:
            R = view_rotation(T_oc[:3, :3], c.view == "pitched")
            view, valid = virtual_view(bgr, self.camera, T_oc[:3, :3].T @ R @ R_FLU_OPTICAL, self.K, (c.width, c.height))
        r = np.asarray(route, float)
        if r.ndim != 2 or len(r) < 2 or r.shape[1] not in (2, 3) or not np.isfinite(r).all():
            raise ValueError("route needs at least two finite points")
        flat = r.shape[1] == 2
        if flat:
            r = np.column_stack([r, np.zeros(len(r))])
        if route_frame == "body":
            r = transform(T_ob, r)
        if flat:
            r[:, 2] = T_oc[2, 3]
        window, info = route_window(r, T_oc[:3, 3], R, c.route_behind, c.route_ahead)
        pixels = patches(view)
        t1 = clock()
        feature = self.backend.encode(pixels)
        t2 = clock()
        frames, roles = self.history.add(_Frame(t, T_oc[:3, 3].copy(), R, feature))
        ages = [(f.t - t) * c.age_scale for f in frames]
        meta = np.concatenate([token_metadata(*view.shape[:2], a, q) for a, q in zip(ages, roles)])
        xyz, logits, arrival = self.backend.head(window, [f.feature for f in frames], meta)
        t3 = clock()
        if not (np.isfinite(xyz).all() and np.isfinite(logits).all() and np.isfinite(arrival).all()):
            self.reset()    # an FP16 overflow in one cached feature would spoil every later prediction
            raise ValueError("the network returned non-finite values")

        e = np.exp(logits - logits.max(1, keepdims=True))
        actions = e / e.sum(1, keepdims=True)
        arrival = 1 / (1 + np.exp(-arrival))
        in_body = transform(inv(T_ob) @ make(R, T_oc[:3, 3]), xyz.astype(float))[:, :2]
        offset = (inv(T_ob) @ T_oc)[:2, 3]
        path = StampedPath(t, camera_to_body_path(in_body, offset), T_ob, "lingbot_local", goal_id, float(actions[0].max()))
        arrived = bool(arrival[0] >= c.arrival_threshold and np.linalg.norm(xyz[0, :2]) <= 0.1)
        ms = {"preprocess": (t1 - t0) * 1e3, "vision": (t2 - t1) * 1e3, "head": (t3 - t2) * 1e3, "total": (clock() - t0) * 1e3}
        return LocalModelOutput(path, xyz, actions, arrival, arrived, ages, valid, {**ms, "route_offset_m": info["offset"]})


# ---- worker process -------------------------------------------------------------------------------
class PlannerModel:
    """`realtime.vision.worker` model: BGR image in; (10, 7) array out: body path x y, action probabilities (3), arrival, unused.
    Request header: t_obs, T_odom_body and T_odom_cam (row-major lists), route, goal_id."""

    def __init__(self, camera: dict, T_body_cam: list, backend: dict, config: dict | None = None):
        cam = CameraModel(camera["name"], camera["width"], camera["height"], np.array(camera["K"], float).reshape(3, 3),
                          np.array(camera.get("D", [0.0] * 4), float), camera.get("model", "pinhole"))
        options = {k: v for k, v in backend.items() if k != "kind"}
        self.planner = LingBotLocalPlanner(BACKENDS[backend.get("kind", "onnx")](**options), cam, np.array(T_body_cam, float).reshape(4, 4),
                                           LingBotLocalConfig(**(config or {})))
        for _ in range(3):  # warm-up: the first runs allocate memory and compile kernels
            self.planner.predict(np.zeros((cam.height, cam.width, 3), np.uint8), time.monotonic(), np.eye(4), [[0, 0], [2, 0]], -1)

    def __call__(self, image: np.ndarray, h: dict) -> tuple[np.ndarray, dict]:
        T_cam = h.get("T_odom_cam")
        o = self.planner.predict(image, h["t_obs"], np.array(h["T_odom_body"]).reshape(4, 4), np.array(h["route"]), h.get("goal_id", 0),
                                 T_odom_cam=None if T_cam is None else np.array(T_cam).reshape(4, 4))
        out = np.column_stack([o.path.points_body[:, :2], o.actions, o.arrival, np.zeros(HORIZON)]).astype(np.float32)
        return out, {"confidence": o.path.confidence, "arrived": o.arrived, "ms": {k: round(v, 3) for k, v in o.ms.items()}}


def route_model(delay: float = 0.0, **_):
    """Stands in for `PlannerModel` where there are no weights: it answers with the route that it was given."""
    def answer(image: np.ndarray, h: dict) -> tuple[np.ndarray, dict]:
        time.sleep(delay)
        T = np.array(h["T_odom_body"]).reshape(4, 4)
        p = transform(inv(T), np.column_stack([np.array(h["route"]), np.full(len(h["route"]), T[2, 3])]))
        way, _ = route_window(p, np.zeros(3), np.eye(3), 0.0, 0.25 * HORIZON, HORIZON + 1)
        return np.column_stack([way[1:, :2], np.zeros((HORIZON, 5))]).astype(np.float32), {"confidence": 1.0}
    return answer


def planner_request(T_odom_body: np.ndarray, route: np.ndarray, T_odom_cam: np.ndarray | None = None, goal_id: int = 0) -> dict:
    """Header for `ModelWorker.submit`. Only the neighbourhood of the robot is sent: shared-memory headers hold 4 KB."""
    r = np.asarray(route, float)
    p = np.zeros(3)
    p[:2] = np.asarray(T_odom_body)[:2, 3]
    near, _ = route_window(np.column_stack([r[:, :2], np.zeros(len(r))]), p, np.eye(3), 1.0, 5.0, 49)
    out = {"T_odom_body": np.round(np.asarray(T_odom_body, float), 7).ravel().tolist(), "goal_id": int(goal_id),
           "route": np.round(near[:, :2] + p[:2], 3).tolist()}
    if T_odom_cam is not None:
        out["T_odom_cam"] = np.round(np.asarray(T_odom_cam, float), 7).ravel().tolist()
    return out


def stamped_path(result) -> StampedPath:
    """Turns a `worker.ModelResult` of `PlannerModel` into the input of the navigator."""
    return StampedPath(result.t_obs, result.data[:, :2].astype(float), np.array(result.request["T_odom_body"]).reshape(4, 4), "lingbot_local",
                       result.request.get("goal_id", 0), result.info["confidence"])


# ---- predictors for realtime/simulation/closed_loop.py --------------------------------------------
def _route_odom(sim) -> np.ndarray | None:
    path = sim.core.nav.path
    if sim.core.nav.goal is None or path is None or len(path) < 2:
        return None
    return transform(inv(sim.core.backend.T_map_odom), np.column_stack([path, np.zeros(len(path))]))[:, :2]


@dataclass
class OracleConfig:
    period: float = 0.2
    horizon: float = 2.5             # [m]
    points: int = HORIZON
    lateral_bias: float = 0.0        # constant sideways offset, reached after 0.5 m [m]
    yaw_bias: float = 0.0            # [rad]
    noise: float = 0.0               # standard deviation of the smooth lateral error at the end of the horizon [m]
    dropout: float = 0.0             # probability of losing a prediction
    anchor: str = "observation"      # "delivery" reproduces the usual mistake: the path is read in the body frame at arrival


class OraclePredictor:
    """Stands in for a learned planner with known errors: follows the global route from the observation pose and arrives late."""

    def __init__(self, config: OracleConfig | None = None):
        self.cfg = config or OracleConfig()
        if self.cfg.anchor not in ("observation", "delivery"):
            raise ValueError(f"unknown anchor {self.cfg.anchor!r}")
        self.period = self.cfg.period
        self.busy = False
        self.sent = self.skipped = 0
        self.delays: list[float] = []

    def predict(self, route: np.ndarray, T_odom_body: np.ndarray, rng: np.random.Generator) -> np.ndarray:
        """(points, 2) in the body frame at the observation."""
        c = self.cfg
        p = transform(inv(T_odom_body), np.column_stack([route, np.full(len(route), T_odom_body[2, 3])]))[:, :2]
        seg = np.diff(p, axis=0)
        l2 = np.maximum((seg ** 2).sum(1), 1e-12)
        u = np.clip((-p[:-1] * seg).sum(1) / l2, 0, 1)
        k = int(np.argmin(np.linalg.norm(p[:-1] + u[:, None] * seg, axis=1)))
        arc = np.r_[0.0, np.cumsum(np.sqrt(l2))]
        s = np.linspace(0, c.horizon, c.points + 1)[1:]
        at = np.minimum(arc[k] + u[k] * np.sqrt(l2[k]) + s, arc[-1])
        q = np.column_stack([np.interp(at, arc, p[:, i]) for i in range(2)])
        d = np.column_stack([np.interp(np.minimum(at + 0.1, arc[-1]), arc, p[:, i]) for i in range(2)]) \
            - np.column_stack([np.interp(np.maximum(at - 0.1, 0), arc, p[:, i]) for i in range(2)])
        d /= np.maximum(np.linalg.norm(d, axis=1, keepdims=True), 1e-9)
        lateral = c.lateral_bias * np.minimum(s / 0.5, 1) + c.noise * float(rng.normal()) * s / c.horizon
        q = q + lateral[:, None] * np.column_stack([-d[:, 1], d[:, 0]])
        return q @ rot("z", c.yaw_bias)[:2, :2].T

    def tick(self, sim) -> None:
        if self.busy or sim.fault("model_loss"):
            self.skipped += self.busy
            return
        t = sim.robot.t
        route, pose = _route_odom(sim), sim.core.body_pose(t)
        if route is None or pose is None:
            return
        points, goal = self.predict(route, pose[0], sim.rng), sim.core.nav.goal.id
        delay = sim.run_cfg.latency.draw("model", sim.rng)
        lost = self.cfg.dropout > 0 and sim.rng.random() < self.cfg.dropout
        self.busy = True
        self.delays.append(delay)
        sim.at(t + delay, self._deliver, sim, t, points, pose[0], goal, lost)

    def _deliver(self, sim, t: float, points: np.ndarray, T: np.ndarray, goal: int, lost: bool) -> None:
        self.busy = False
        if lost or sim.fault("model_loss"):
            return
        if self.cfg.anchor == "delivery":
            t = sim.robot.t
            p = sim.core.body_pose(t)
            if p is None:
                return
            T = p[0]
        sim.core.prediction = StampedPath(t, points, T, "oracle", goal)
        self.sent += 1


class RealPredictor:
    """Runs the network on the simulated camera. The simulation needs `RunConfig.camera`. By default the measured inference
    time is injected as latency; `latency="draw"` uses the configured model latency, which keeps a run reproducible."""

    def __init__(self, planner: LingBotLocalPlanner, period: float = 0.2, latency: str = "measured", apply: bool = True, keep: int = 0):
        self.planner, self.period, self.latency, self.apply, self.keep = planner, period, latency, apply, keep
        self.busy = False
        self.t_last = -np.inf
        self.log: list[dict] = []
        self.images: list[np.ndarray] = []
        self._newest: tuple | None = None

    def _watch(self, sim) -> None:
        """Taps the images on their way to the core, which releases them after colour fusion."""
        offer = sim.core.offer_image

        def tap(camera_id, cam, image, t, **kw):
            self._newest = (t, image)
            return offer(camera_id, cam, image, t, **kw)
        sim.core.offer_image = tap
        self._watched = sim

    def tick(self, sim) -> None:
        if getattr(self, "_watched", None) is not sim:
            self._watch(sim)
        if self.busy or self._newest is None or self._newest[0] <= self.t_last or sim.fault("model_loss"):
            return
        t, image = self._newest
        route, pose, s = _route_odom(sim), sim.core.body_pose(t), sim.core.lio.state_at(t)
        if route is None or pose is None or s is None:
            return
        self.t_last = t
        T_cam = np.asarray(s[0]) @ sim.camera.model.T_imu_cam
        # The levelled body frame has its origin on the ground, the camera pose keeps the height of the odometry.
        o = self.planner.predict(image, t, pose[0], route, sim.core.nav.goal.id, T_odom_cam=T_cam)
        delay = o.ms["total"] / 1e3 if self.latency == "measured" else sim.run_cfg.latency.draw("model", sim.rng)
        window, _ = route_window(np.column_stack([route, np.zeros(len(route))]), np.r_[pose[0][:2, 3], 0.0], rot("z", yaw_of(pose[0])))
        self.log.append({"t": t, "delay": delay, "path": o.path.points_odom[:, :2], "actions": o.actions, "arrival": o.arrival,
                         "deviation": path_deviation(o.path.points_body[:, :2], window[:, :2]), "vision_ms": o.ms["vision"], "head_ms": o.ms["head"]})
        if len(self.images) < self.keep:
            self.images.append(image.copy())
        self.busy = True
        sim.at(sim.robot.t + delay, self._deliver, sim, o.path)

    def _deliver(self, sim, path: StampedPath) -> None:
        self.busy = False
        if self.apply and not sim.fault("model_loss"):
            sim.core.prediction = path


def path_deviation(points: np.ndarray, route: np.ndarray) -> np.ndarray:
    """Distance of every point to a polyline."""
    a, d = route[:-1], np.diff(route, axis=0)
    u = np.clip(((points[:, None] - a) * d).sum(-1) / np.maximum((d ** 2).sum(-1), 1e-12), 0, 1)
    return np.linalg.norm(points[:, None] - a - u[..., None] * d, axis=-1).min(1)
