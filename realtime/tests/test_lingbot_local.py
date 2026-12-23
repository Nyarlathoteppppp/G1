"""LingBot local planner bridge and the generic model worker. No weights, no network, no GPU.

Set LINGBOT_NAVI_SOURCE (checkout) and LINGBOT_NAVI_WEIGHTS (output of fusion/prepare_local.py) and use an environment with
PyTorch and Transformers to run the comparison with the released planner as well.
"""
import math
import os
import signal
import subprocess
import sys
import time

import cv2
import numpy as np
import pytest

from realtime.config import g1
from realtime.geometry import inv, make, rot, transform
from realtime.sensors.types import CameraModel
from realtime.vision import lingbot_local as L
from realtime.vision.worker import ROOT, ModelWorker, WorkerConfig

FAKE = "realtime.vision.worker:fake_model"


def dot_image(cam: CameraModel, R_world_cam: np.ndarray, direction: np.ndarray) -> np.ndarray:
    """Image with one bright spot where the camera sees the given world direction."""
    ray = R_world_cam.T @ direction
    u, v = L._project(cam, ray[None])[0]
    im = np.zeros((cam.height, cam.width, 3), np.uint8)
    y, x = np.mgrid[0:cam.height, 0:cam.width]
    im[:] = (255 * np.exp(-((x - u) ** 2 + (y - v) ** 2) / 18))[..., None]
    return im


def centroid(im: np.ndarray) -> np.ndarray:
    w = im[..., 0].astype(float)
    y, x = np.mgrid[0:im.shape[0], 0:im.shape[1]]
    return np.array([(w * x).sum(), (w * y).sum()]) / w.sum()


@pytest.mark.parametrize("model,D", [("pinhole", [0, 0, 0, 0]), ("radtan", [-0.2, 0.05, 1e-3, -5e-4, 0]), ("equidistant", [-0.05, 0.004, 0, 0])])
def test_virtual_view_is_level(model, D):
    cam = CameraModel("c", 640, 480, np.array([[330, 0, 318], [0, 332, 243], [0, 0, 1.0]]), np.array(D, float), model)
    cfg = L.LingBotLocalConfig()
    K = L.view_intrinsics(cfg)
    R_oc = rot("z", 0.7) @ rot("y", math.radians(15)) @ rot("x", math.radians(4)) @ L.R_FLU_OPTICAL
    R_view = L.view_rotation(R_oc, False)
    assert np.allclose(R_view[:, 2], [0, 0, 1]) and abs(math.atan2(R_view[1, 0], R_view[0, 0]) - 0.7) < 0.03
    d = R_view @ np.array([1.0, 0.25, -0.2])        # left of the optical axis and below the horizon
    out, valid = L.virtual_view(dot_image(cam, R_oc, d), cam, R_oc.T @ R_view @ L.R_FLU_OPTICAL, K, (640, 480))
    expected = np.array([K[0, 2] - 0.25 * K[0, 0], K[1, 2] + 0.2 * K[1, 1]])
    assert np.linalg.norm(centroid(out) - expected) < 0.3
    assert 0.5 < valid < 1.0


@pytest.mark.parametrize("model", ["pinhole", "equidistant"])
def test_virtual_view_of_a_large_image_does_not_alias(model):
    """Pixel noise in a 3 x larger source has to average out, and positions must not shift."""
    cam = CameraModel("c", 1920, 1280, np.array([[984.0, 0, 952], [0, 984.0, 638], [0, 0, 1]]), np.zeros(4), model)
    K, R = L.view_intrinsics(L.LingBotLocalConfig()), np.eye(3)
    noise = np.repeat(np.random.default_rng(0).integers(0, 256, (1280, 1920, 1), np.uint8), 3, 2)
    out, _ = L.virtual_view(noise, cam, R, K, (640, 480))
    assert out[200:280, 280:360, 0].std() < 0.4 * noise.std()              # plain interpolation: about 0.7
    d = R @ np.array([-0.3, 0.2, 1.0])
    out, valid = L.virtual_view(dot_image(cam, R, d), cam, np.eye(3), K, (640, 480))
    assert np.linalg.norm(centroid(out) - (K[:2, 2] + K[0, 0] * np.array([-0.3, 0.2]))) < 0.1 and valid > 0.8


def test_patches_layout():
    im = np.random.default_rng(0).integers(0, 256, (64, 96, 3), np.uint8)
    p = L.patches(im)
    assert p.shape == (24, 1536) and p.dtype == np.float32
    q = p.reshape(24, 3, 2, 16, 16)
    assert np.array_equal(q[:, :, 0], q[:, :, 1])
    rgb = (im[:, :, ::-1].astype(np.float32) - 127.5) / 127.5
    # Second merge block (columns 32-63), its third patch is the lower left one.
    assert np.array_equal(q[6, :, 0], rgb[16:32, 32:48].transpose(2, 0, 1))
    with pytest.raises(ValueError):
        L.patches(im[:60])


def test_route_window():
    route = np.array([[-3, 1, 0], [10, 1, 0.0]])
    w, info = L.route_window(route, np.array([2.0, 0, 0]), rot("z", math.pi / 2))
    assert np.allclose(np.diff(w, axis=0), [0, -0.3, 0], atol=1e-5)          # 4.5 m over 15 steps, +x of the world is right
    assert np.allclose(w[0], [1, 0.5, 0], atol=1e-5) and abs(info["offset"] - 1) < 1e-6
    w, info = L.route_window(route, np.array([9.0, 1, 0]), np.eye(3))
    assert abs(w[-1, 0] - 1) < 1e-5 and abs(info["ahead"] - 1) < 1e-5


def test_history_uses_time_and_motion():
    h = L.ImageHistory(L.LingBotLocalConfig(reference_period=0.6))
    for k in range(31):                                                    # 0.5 m/s, 5 Hz
        frames, roles = h.add(L._Frame(0.2 * k, np.array([0.1 * k, 0, 0]), np.eye(3), k))
    assert [f.feature for f in frames] == [10, 15, 20, 25, 30]
    assert roles.tolist() == [[1, 0, 0]] * 4 + [[0, 1, 1]]
    frames, roles = h.add(L._Frame(6.2, np.array([3.1, 0, 0]), np.eye(3), 31))
    assert [f.feature for f in frames] == [15, 20, 25, 30, 31] and roles[3].tolist() == [1, 1, 0] and roles[4].tolist() == [0, 0, 1]
    assert h.stale(6.2, np.array([3.1, 0, 0])) and h.stale(12.0, np.array([3.1, 0, 0])) and h.stale(6.3, np.array([5.0, 0, 0]))


class EchoBackend:
    """Predicts the route itself: slot k is the route point about 0.25 (k + 1) m ahead."""

    def __init__(self):
        self.encoded = 0

    def encode(self, pixels):
        self.encoded += 1
        return np.zeros((len(pixels) // 4, L.VISION_WIDTH), np.float32)

    def head(self, route, features, metadata):
        assert route.shape == (16, 3) and len(metadata) == sum(len(f) for f in features)
        s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(route, axis=0), axis=1))]
        at = s[np.argmin(np.linalg.norm(route, axis=1))] + 0.25 * np.arange(1, 11)
        xyz = np.column_stack([np.interp(at, s, route[:, i]) for i in range(3)]).astype(np.float32)
        logits = np.tile(np.array([0, 0, 3.0], np.float32), (10, 1))
        return xyz, logits, np.full(10, -4, np.float32)


@pytest.mark.parametrize("view", ["level", "pitched"])
def test_planner_frames(view):
    """A straight route in the odometry frame comes back as the same straight line for any robot pose and camera mounting."""
    cam = g1.forward_camera()
    T_bc = make(rot("z", 0.1) @ rot("y", math.radians(15)) @ L.R_FLU_OPTICAL, [0.1, 0.05, 1.2])
    be = EchoBackend()
    p = L.LingBotLocalPlanner(be, cam, T_bc, L.LingBotLocalConfig(view=view))
    route = np.array([[0, 0], [10.0, 5.0]])
    n = np.array([-5, 10]) / math.hypot(5, 10)
    for k in range(4):
        x = np.array([1.0 + 0.1 * k, 0.5 + 0.05 * k])
        T = make(rot("z", 0.2 + 0.1 * k), [*x, 0.3])
        o = p.predict(np.full((480, 640, 3), 90, np.uint8), 10 + 0.2 * k, T, route, goal_id=3)
        assert np.abs(o.path.points_odom[2:, :2] @ n).max() < 0.075        # at most the lever arm of the camera
        assert np.allclose(np.linalg.norm(np.diff(o.path.points_odom[3:, :2], axis=0), axis=1), 0.25, atol=0.02)
        assert o.path.goal_id == 3 and o.path.t_obs == 10 + 0.2 * k and not o.arrived
    assert be.encoded == 4
    body = transform(inv(T), np.column_stack([route, np.full(2, 0.3)]))[:, :2]
    o2 = p.predict(np.full((480, 640, 3), 90, np.uint8), 11.0, T, body, 3, route_frame="body")
    assert np.allclose(o2.path.points_odom, o.path.points_odom, atol=1e-4)
    p.predict(np.zeros((480, 640, 3), np.uint8), 11.2, T, route, goal_id=4)
    assert len(p.history.keyframes) == 1                                   # new goal, new history


def test_bad_poses_and_network_outputs_are_rejected():
    class Overflow(EchoBackend):
        broken = False

        def head(self, *a):
            xyz, logits, arrival = super().head(*a)
            return (xyz * np.nan if self.broken else xyz), logits, arrival

    be = Overflow()
    p = L.LingBotLocalPlanner(be, g1.forward_camera(), make(L.R_FLU_OPTICAL, [0.1, 0, 1.2]))
    im, route = np.zeros((480, 640, 3), np.uint8), [[0, 0], [5, 0]]
    p.predict(im, 1.0, np.eye(4), route)
    with pytest.raises(ValueError, match="finite"):
        p.predict(im, 1.2, np.full((4, 4), np.nan), route)
    assert len(p.history.keyframes) == 1 and p.history.last.t == 1.0        # the bad pose left no trace
    be.broken = True
    with pytest.raises(ValueError, match="non-finite"):
        p.predict(im, 1.4, np.eye(4), route)
    be.broken = False
    assert p.predict(im, 1.6, np.eye(4), route).image_ages == [0.0]         # started over without the suspicious features


def test_camera_offset_on_a_curve():
    a = np.linspace(0, math.pi / 2, 60)[1:]
    body = np.column_stack([np.sin(a), 1 - np.cos(a)])                      # circle with radius 1
    off = np.array([0.1, 0.0])
    camera = body + 0.1 * np.column_stack([np.cos(a), np.sin(a)])
    k = np.arange(8, 59, 10)
    assert np.abs(L.camera_to_body_path(camera[k], off) - body[k]).max() < 0.03


# ---- simulation adapters ----------------------------------------------------------------------------
class StubSim:
    class _Latency:
        def draw(self, name, rng):
            return 0.7

    def __init__(self):
        self.robot = type("R", (), {"t": 5.0})()
        self.run_cfg = type("C", (), {"latency": self._Latency()})()
        self.rng = np.random.default_rng(0)
        self.queue = []
        nav = type("N", (), {"path": np.array([[0, 0], [8.0, 0]]), "goal": type("G", (), {"id": 2})()})()
        self.core = type("Core", (), {"nav": nav, "backend": type("B", (), {"T_map_odom": np.eye(4)})(), "prediction": None})()
        self.core.body_pose = lambda t: (make(rot("z", 0.3), [0.5 * t, 0.2, 0.0]), np.zeros(3), 0.0)

    def fault(self, kind):
        return None

    def at(self, t, fn, *a):
        self.queue.append((t, fn, a))


def test_oracle_predictor_uses_the_observation_pose():
    sim, o = StubSim(), L.OraclePredictor()
    o.tick(sim)
    o.tick(sim)                                                            # busy: one inference at a time
    assert len(sim.queue) == 1 and o.skipped == 1 and sim.core.prediction is None
    t, fn, a = sim.queue.pop()
    sim.robot.t = t
    sim.core.nav.path = np.array([[0, 5], [8.0, 5]])                      # the route changed meanwhile
    fn(*a)
    p = sim.core.prediction
    assert abs(t - 5.7) < 1e-9 and p.t_obs == 5.0 and p.goal_id == 2
    assert np.allclose(p.points_odom[:, 1], 0, atol=1e-9) and np.allclose(p.points_odom[:, 0], 2.5 + 0.25 * np.arange(1, 11))
    naive = L.OraclePredictor(L.OracleConfig(anchor="delivery"))
    sim = StubSim()
    naive.tick(sim)
    t, fn, a = sim.queue.pop()
    sim.robot.t = t
    fn(*a)
    assert np.allclose(sim.core.prediction.points_odom[0] - p.points_odom[0], [0.35, 0, 0], atol=1e-9)   # shifted by the travelled distance


def test_oracle_bias():
    sim, o = StubSim(), L.OraclePredictor(L.OracleConfig(lateral_bias=0.2))
    o.tick(sim)
    sim.queue[0][1](*sim.queue[0][2])
    y = sim.core.prediction.points_odom[:, 1]
    assert np.allclose(y[1:], 0.2, atol=1e-9) and abs(y[0] - 0.1) < 1e-9


# ---- worker -----------------------------------------------------------------------------------------
def worker(tag, **kw) -> ModelWorker:
    base = dict(input_bytes=64 * 64, output_bytes=4096, timeout=0.6, start_timeout=20.0, restart_delay=0.05, max_age=5.0)
    return ModelWorker(WorkerConfig(f"test_{tag}", FAKE, **{**base, **kw}))


def wait_result(w, timeout=15.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        r = w.poll()
        if r is not None:
            return r
        time.sleep(0.002)
    raise AssertionError(f"no result: {w.status()}")


def drive_until_restarted(w, n):
    """Submits the poisoned request and keeps measuring how long the caller is blocked."""
    slowest = 0.0
    w.submit(np.zeros(4, np.uint8), time.monotonic(), n=n)
    end = time.monotonic() + 25
    while (w.restarts < 1 or w.state != "ready") and time.monotonic() < end:
        a = time.perf_counter()
        w.submit(np.zeros(4, np.uint8), time.monotonic(), n=0) if w.restarts else w.poll()
        slowest = max(slowest, time.perf_counter() - a)
        time.sleep(0.005)
    assert w.restarts == 1 and w.state == "ready", w.status()
    return slowest


def test_worker_round_trip_and_latest_only():
    with worker("ok", args={"delay": 0.15}) as w:
        assert w.wait_ready(20)
        T = make(rot("z", 0.4), [1, 2, 3])
        t = time.monotonic()
        for n in range(1, 11):
            assert w.submit(np.full((8, 8), n, np.uint8), t + n * 1e-3, T, n=n, goal_id=7)
            time.sleep(0.01)
        r = wait_result(w)
        while r.info["n"] != 10:
            r = wait_result(w)
        assert r.data[0] == 10 and r.t_obs == t + 0.01 and r.request["goal_id"] == 7
        assert np.allclose(np.array(r.request["T_odom_body"]).reshape(4, 4), T)
        assert 140 < r.infer_ms < 1000 and r.queue_ms >= 0 and r.age > 0.14
        assert w.results <= 4                                              # the requests in between were replaced, not queued


def test_worker_survives_hang():
    with worker("hang", args={"hang_on": 5}) as w:
        assert w.wait_ready(20)
        pid = w.status()["pid"]
        slowest = drive_until_restarted(w, 5)
        assert w.timeouts == 1 and w.status()["pid"] != pid
        with pytest.raises(ProcessLookupError):
            os.kill(pid, 0)
        w.submit(np.full(4, 9, np.uint8), time.monotonic(), n=1)
        r = wait_result(w)
        while r.info["n"] != 1:
            r = wait_result(w)
        assert r.data[0] == 9
        assert slowest < 0.25                                              # generous: shared machine


def test_worker_survives_crash():
    with worker("crash", args={"crash_on": 5}) as w:
        assert w.wait_ready(20)
        drive_until_restarted(w, 5)
        assert w.crashes == 1 and f"code {-signal.SIGSEGV}" in w.last_error


def test_worker_drops_late_results_and_reports_errors():
    with worker("late", args={"delay": 0.3, "raise_on": 2}, max_age=0.2, timeout=2.0) as w:
        assert w.wait_ready(20)
        w.submit(np.zeros(4, np.uint8), time.monotonic(), n=1)
        end = time.monotonic() + 10
        while not w.expired and time.monotonic() < end:
            assert w.poll() is None
            time.sleep(0.005)
        assert w.expired == 1
        w.submit(np.zeros(4, np.uint8), time.monotonic(), n=2)
        while not w.errors and time.monotonic() < end:
            time.sleep(0.005)
        assert w.errors == 1 and "bad input" in w.last_error and w.restarts == 0


def test_child_cleans_up_after_a_killed_parent():
    code = ("import time\nfrom realtime.vision.worker import *\n"
            f"w = ModelWorker(WorkerConfig('test_orphan', {FAKE!r}, input_bytes=64, output_bytes=64))\nw.start()\n"
            "print(w.wait_ready(20), w.status()['pid'], flush=True)\ntime.sleep(60)")
    p = subprocess.Popen([sys.executable, "-I", "-c", f"import sys; sys.path.insert(0, {ROOT!r})\n{code}"], stdout=subprocess.PIPE, text=True)
    ready, pid = p.stdout.readline().split()
    assert ready == "True" and [f for f in os.listdir("/dev/shm") if f"test_orphan_{p.pid}" in f]
    p.kill()
    p.wait()
    end = time.monotonic() + 15
    while [f for f in os.listdir("/dev/shm") if f"test_orphan_{p.pid}" in f] and time.monotonic() < end:
        time.sleep(0.05)
    assert not [f for f in os.listdir("/dev/shm") if f"test_orphan_{p.pid}" in f]
    time.sleep(0.1)
    with open(f"/proc/{pid}/stat") if os.path.exists(f"/proc/{pid}/stat") else open(os.devnull) as f:
        assert f.read().split(")")[-1].split()[:1] in ([], ["Z"])


def test_worker_that_cannot_load_backs_off():
    w = ModelWorker(WorkerConfig("test_missing", "realtime.vision.worker:no_such_model", input_bytes=64, output_bytes=64, restart_delay=0.05))
    with w:
        end = time.monotonic() + 15
        while w.restarts < 2 and time.monotonic() < end:
            w.submit(np.zeros(4, np.uint8), time.monotonic())
            time.sleep(0.01)
        assert w.restarts >= 2 and w.results == 0
    assert w.status()["state"] == "stopped"
    assert not [f for f in os.listdir("/dev/shm") if f"test_missing_{os.getpid()}" in f]


def test_watchdog_survives_a_failed_start(monkeypatch):
    """Shared memory may be exhausted for a moment. The supervising thread must report that and try again."""
    from realtime.vision import worker as W

    real, calls = W.SharedLatest, []

    def flaky(*a):
        calls.append(a)
        if len(calls) == 2:
            raise OSError(28, "No space left on device")
        return real(*a)
    monkeypatch.setattr(W, "SharedLatest", flaky)
    with worker("nospace") as w:
        assert w.wait_ready(20) and w.restarts == 1 and "No space" in w.last_error
        w.submit(np.full(4, 3, np.uint8), time.monotonic(), n=1)
        assert wait_result(w).data[0] == 3


def test_slow_status_reads_do_not_stop_a_healthy_child():
    with worker("overtaken") as w:
        assert w.wait_ready(20)
        read = w._status.read
        w._started -= 1e6                                                  # as if it had been running for a long time
        w._status.read = lambda only_new=True: None                        # the writer overtook every attempt
        time.sleep(0.2)
        w._status.read = read
        time.sleep(0.1)
        assert w.restarts == 0 and w.state == "ready"


# ---- comparison with the released planner ------------------------------------------------------------
def test_matches_released_planner():
    source, weights = os.environ.get("LINGBOT_NAVI_SOURCE"), os.environ.get("LINGBOT_NAVI_WEIGHTS")
    if not source or not weights:
        pytest.skip("needs the LingBot-Navi checkout and weights, which are not part of the repository")
    pytest.importorskip("torch")
    pytest.importorskip("transformers")
    from PIL import Image

    from realtime.geometry import matrix_to_quat

    sys.path.insert(0, source)
    from lingbot_navi.local_planner import LocalPlanner

    size = (320, 256)
    route = np.array([[0, 0, 0], [2, 0.1, 0], [4, 1.0, 0], [6, 3, 0.0]])
    official = LocalPlanner.from_pretrained(f"{weights}/local_planner/checkpoint.pt", f"{weights}/navigation_transformer", device="cpu").start(route)
    cfg = L.LingBotLocalConfig(width=size[0], height=size[1], view="raw", reference_period=0.3)
    cam = CameraModel("raw", *size, L.view_intrinsics(cfg))
    mine = L.LingBotLocalPlanner(L.TorchBackend(weights, source, "bf16", 2, size), cam, make(L.R_FLU_OPTICAL), cfg)
    v, u = np.mgrid[0:size[1], 0:size[0]]
    for k in range(5):
        im = np.stack([(u + 9 * k) % 256, 127 + 100 * np.sin(v / 19), 127 + 100 * np.cos((u + v) / 31)], -1).astype(np.uint8)
        im = cv2.GaussianBlur(im, (5, 5), 1)
        T = make(rot("z", 0.05 * k), [0.3 * k, 0, 0])
        a = official.step(Image.fromarray(im[:, :, ::-1]), position=T[:3, 3], rotation_xyzw=matrix_to_quat(T[:3, :3])).prediction
        b = mine.predict(im, 0.1 * k, T, route)
        assert np.abs(a.local_trajectory_ego - b.points_view).max() < 1e-5
        assert np.abs(a.action_probabilities - b.actions).max() < 1e-5 and np.abs(a.arrival_probabilities - b.arrival).max() < 1e-5
