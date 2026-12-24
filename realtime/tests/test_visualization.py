import re
import struct
import time
import urllib.error
import urllib.request

import numpy as np
import pytest

from realtime import _core
from realtime.geometry import make, rot
from realtime.mapping.backend import MapBackend
from realtime.runtime.core import RealtimeCore
from realtime.visualization import live
from realtime.visualization import protocol as pr
from realtime.visualization.protocol import Type

sync_client = pytest.importorskip("websockets.sync.client")


class Mirror:
    """A viewer without graphics: keeps the map that a browser would show."""

    def __init__(self, view, ack: bool = True):
        # The connection stays open until the server closes.
        self.connection = sync_client.connect(f"ws://127.0.0.1:{view.port}/ws", max_size=None, compression=None)
        self.ws = self.connection.__enter__()
        self.ack, self.blocks, self.kinds, self.last, self.seq = ack, {}, [], {}, 0

    def read(self, quiet: float = 0.25, limit: float = 10.0) -> "Mirror":
        """Processes messages until none has arrived for `quiet` seconds."""
        end = time.monotonic() + limit
        while time.monotonic() < end:
            try:
                m = self.ws.recv(timeout=quiet)
            except TimeoutError:
                break
            kind, self.seq, _ = pr.parse_header(m)
            self.kinds.append(kind)
            self.last[kind] = m
            if kind is Type.BLOCKS:
                self.blocks.update(pr.decode_blocks(m))
            elif kind is Type.DELETE:
                for k in pr.decode_delete(m):
                    self.blocks.pop(k, None)
            if self.ack:
                self.acknowledge()
        return self

    def acknowledge(self) -> None:
        self.ws.send(struct.pack("<I", self.seq))

    def points(self, size: float) -> np.ndarray:
        return np.concatenate([np.array(k) * size + b[0] * 1e-3 for k, b in self.blocks.items()]) if self.blocks else np.zeros((0, 3))


@pytest.fixture
def core():
    return RealtimeCore()


@pytest.fixture
def view(core):
    v = live.LiveView(core, port=0, budget_ms=50.0, min_hits=1)
    yield v
    v.close()


def floor(core, x0, x1, scan=1, z=0.02, owner=0, width=4.0):
    g = np.stack(np.meshgrid(np.arange(x0, x1, 0.05) + 0.025, np.arange(0, width, 0.05) + 0.025), -1).reshape(-1, 2)
    p = np.column_stack([g, np.full(len(g), z)]).astype(np.float32)
    core.color.insert(p, owner, scan)
    return p


def flush(view, now, n=40):
    for _ in range(n):
        view.update(now)
        now += 0.5
        if not view.table.pending:
            break
    return now


def same_map(mirror, core):
    a, b = mirror.points(core.color.block_size), core.color.extract(min_hits=1)["xyz"]
    assert len(a) == len(b)
    order = [np.lexsort(np.floor(p / 0.05).astype(int).T) for p in (a, b)]
    # 6 mm is the change that is not worth sending, plus rounding.
    assert np.abs(a[order[0]] - b[order[1]]).max() < 0.0075


def test_blocks_round_trip():
    c = _core.ColorMap()
    xyz = np.random.default_rng(0).uniform(-3, 3, (4000, 3)).astype(np.float32)
    n = len(xyz)
    c.load(xyz, np.tile([1.0, 0.2140, 0.0], (n, 1)), np.ones(n), np.full(n, 3), np.r_[np.zeros(n // 2), np.full(n - n // 2, 400)], np.zeros(n))
    keys = c.changed_blocks(0)
    extracts = [c.extract_block(int(k), 1) for k in keys] + [c.extract_block(int(keys[0]), 1000)]
    blocks = pr.quantize(np.append(keys, keys[0]), extracts, c.block_size)
    assert blocks.pop().n == 0
    assert sum(b.colored for b in blocks) == c.colored(1)
    m = bytes(pr.stamp(pr.encode_blocks(1.5, keys.tolist(), blocks), 7))
    assert pr.parse_header(m) == (Type.BLOCKS, 7, 1.5)
    out = pr.decode_blocks(m)
    assert len(out) == len(keys)
    for index, e in zip(pr.unpack_keys(keys), extracts):
        mm, rgba = out[tuple(index.tolist())]
        assert np.abs(index * c.block_size + mm * 1e-3 - e["xyz"]).max() < 6e-4
        assert (rgba[:, 3] == np.minimum(e["views"], 255)).all()
    assert abs(int(rgba[0, 0]) - 255) <= 1 and abs(int(rgba[0, 1]) - 127) <= 1 and rgba[0, 2] == 0


def test_grid_and_scene_round_trip():
    state, ground = np.zeros((40, 60), np.uint8), np.full((40, 60), np.nan, np.float32)
    state[10:20, 5:30], ground[10:20, 5:30] = 1, 0.123
    state[12, 7] = 2
    T = np.eye(4)
    T[:3, 3] = 1.0, 2.0, 0.5
    g = pr.decode_grid(bytes(pr.encode_grid(Type.LOCAL_GRID, 0.0, state, ground, np.array([-1.0, -2.0]), 0.05, T, 0.4)))
    assert g["state"].shape == (10, 25) and g["state"][2, 2] == 2
    assert g["origin"] == pytest.approx((0.25, 0.5))
    assert g["ground"][0, 0] == 223 and g["ground"][2, 2] == pr.NO_HEIGHT
    assert pr.decode_grid(bytes(pr.encode_grid(Type.GLOBAL_GRID, 0.0, state * 0, None, np.zeros(2), 0.05, T, 0.0)))["state"].size == 0
    s = pr.decode_scene(bytes(pr.encode_scene(0.0, np.ones((3, 3)), np.zeros((0, 3)), np.ones((4, 3)), np.zeros((0, 3)), np.ones((1, 3)), np.ones((2, 8)))))
    assert {k: len(v) for k, v in s.items()} == {"global_path": 3, "local_path": 0, "model_path": 4, "frontiers": 0, "goal": 1, "tracks": 2}


def test_increments_deletions_and_loop_closure(core, view):
    a = Mirror(view)
    floor(core, 0, 2)
    now = flush(view, 0.0)
    same_map(a.read(), core)
    floor(core, 2, 4, scan=2, owner=1)
    now = flush(view, now + 1)
    same_map(a.read(), core)
    # Free space: whole blocks disappear, others only lose points.
    cells = np.stack(np.meshgrid(np.arange(0, 25), np.arange(0, 25), [0]), -1).reshape(-1, 3).astype(np.int32)
    before = core.color.blocks
    assert core.color.erase_cells(cells, 0.05, 100) == 625
    assert core.color.blocks < before
    now = flush(view, now + 1)
    same_map(a.read(), core)
    assert Type.DELETE in a.kinds
    # Loop closure: the second half moves away, its old blocks must not stay behind.
    T = np.eye(4)
    T[:3, 3] = 3.0, 0.4, 0.2
    core.color.reanchor([np.eye(4), T])
    flush(view, now + 1)
    same_map(a.read(), core)
    assert view.points == len(core.color)


def test_trajectory_follows_a_loop_closure():
    backend, tr = MapBackend(), live.Trajectory(spacing=0.1)
    pts = np.random.default_rng(0).uniform(-3, 3, (200, 3)).astype(np.float32)
    x = np.arange(0, 4, 0.2)
    for k, v in enumerate(x):
        backend.add_scan(0.1 * k, make(None, [v, 0, 0]), pts)
        tr.add(backend, np.array([v, 0, -0.8]))
    n = len(backend.keyframes)
    assert n >= 2 and np.allclose(tr.xyz, np.column_stack([x, 0 * x, 0 * x - 0.8]))
    backend.move(make(rot("z", np.pi / 2), [1.0, 0, 0]))
    assert tr.add(backend, np.array([x[-1], 0, -0.8]))
    assert np.allclose(tr.xyz, np.column_stack([0 * x + 1, x, 0 * x - 0.8]))
    assert tr.add(MapBackend(), np.zeros(3)) and len(tr.xyz) == 1               # another map, the old keyframes are gone


def test_late_client_gets_the_complete_map(core, view):
    floor(core, 0, 6)
    flush(view, 0.0)
    b = Mirror(view).read()
    assert b.kinds[0] is Type.HELLO and pr.decode_json(b.last[Type.HELLO])["block"] == pytest.approx(0.4)
    same_map(b, core)


def test_unchanged_blocks_are_not_sent_again(core, view):
    a = Mirror(view)
    floor(core, 0, 2)
    now = flush(view, 0.0)
    a.read()
    n = len(a.kinds)
    floor(core, 0, 2, scan=2)
    flush(view, now + 5)
    a.read()
    assert Type.BLOCKS not in a.kinds[n:] and view.skipped > 0


def test_slow_client_blocks_nobody_and_catches_up(core, view, monkeypatch):
    monkeypatch.setattr(live, "WINDOW", 100_000)
    slow, fast = Mirror(view, ack=False), Mirror(view)
    now, worst = 0.0, 0.0
    for k in range(8):
        floor(core, 0, 8, scan=k + 1, z=0.02 + 0.05 * k)
        t = time.thread_time()
        now = flush(view, now + 1)
        worst = max(worst, time.thread_time() - t)
        fast.read(0.05)
    assert worst < 1.0
    same_map(fast.read(), core)
    slow.read()
    c = max(view.clients, key=lambda c: c.in_flight)
    assert c.window <= c.in_flight < c.window + 2 * live.CHUNK
    assert len(c.missing) + len(c.changed) <= len(view.store) and len(slow.points(0.4)) < len(fast.points(0.4))
    slow.ack = True
    slow.acknowledge()
    same_map(slow.read(), core)


def test_extraction_is_resumable_and_starts_near_the_robot(core):
    view = live.LiveView(core, port=0, budget_ms=1.0, min_hits=1)
    try:
        floor(core, 0, 40, width=20.0)
        view.update(0.0)
        first = view.table.center[view.table.sent > -np.inf]
        assert 0 < len(first) < len(view.table)
        assert np.linalg.norm(first, axis=1).max() < np.linalg.norm(view.table.center, axis=1).max() / 2
        for k in range(1, 3000):
            view.update(0.1 * k)
            if not view.table.pending:
                break
            time.sleep(0.001)
        same_map(Mirror(view).read(), core)
    finally:
        view.close()


def erase_corner(core):
    cells = np.stack(np.meshgrid(np.arange(0, 25), np.arange(0, 25), [0]), -1).reshape(-1, 3).astype(np.int32)
    core.color.erase_cells(cells, 0.05, 100)


def test_failure_in_update_does_not_reach_the_caller(core, view, monkeypatch, caplog):
    a = Mirror(view)
    monkeypatch.setattr(view, "_map", lambda *a: 1 / 0)
    view.update(0.0)
    view.update(1.0)
    assert core.lat.summary()["events"]["live_view_error"] == 2
    assert len(caplog.records) == 1
    assert pr.decode_json(a.read().last[Type.STATUS])["errors"] == 2


def test_failing_part_loses_no_map_changes(core, view, monkeypatch):
    a = Mirror(view)
    floor(core, 0, 2)
    now = flush(view, 0.0)
    with monkeypatch.context() as m:
        m.setattr(view, "_status", lambda now: 1 / 0)               # fails in the calling thread
        erase_corner(core)
        view.update(now + 1)
        m.setattr(view, "_status", lambda now: {"x": float("nan")})  # fails in the network thread
        floor(core, 3, 4, scan=2)
        view.update(now + 2)
        view.update(now + 3)
    same_map(a.read(), core)
    assert core.lat.summary()["events"]["live_view_error"] >= 2


def test_deletion_is_not_forgotten_when_the_map_stops_changing(core, view):
    a = Mirror(view)
    floor(core, 0, 2)
    now = flush(view, 0.0) + 1
    T = np.eye(4)
    for k, x in enumerate((5.0, -3.0)):             # two corrections in quick succession, then nothing
        T[0, 3] = x
        core.color.reanchor([T])
        view.update(now + 0.1 * k)
    flush(view, now + 0.2)
    view.update(now + 30)
    same_map(a.read(), core)


def test_another_map_replaces_the_old_one(core, view):
    a = Mirror(view)
    for k in range(5):
        floor(core, 0, 2, scan=k)
    now = flush(view, 0.0)
    core.color = _core.ColorMap()
    floor(core, 6, 7)
    flush(view, now + 1)
    same_map(a.read(), core)


def test_a_stop_is_sent_at_once(core, view):
    from realtime.safety.supervisor import SafetyInput

    a = Mirror(view)
    view.update(0.0)
    view.update(0.1)
    assert a.read().kinds.count(Type.STATUS) == 1
    core.last_safety = core.safety.step(SafetyInput(
        now=0.2, lidar_age=9.0, imu_age=9.0, command=np.zeros(3), command_age=0.0, match_ratio=1.0, position_sigma=0.0, localisation_ok=False,
        tilt=0.0, body_rate=0.0, velocity=np.zeros(3), points_body=None, points_age=9.0, estop=True))
    view.update(0.2)
    s = pr.decode_json(a.read().last[Type.STATUS])
    assert s["safety"] == core.last_safety.state.value and "estop" in s["reasons"]


def test_message_ages_can_be_judged_by_the_page(core, view):
    """A page that is opened while the mapping thread hangs must not show the last pose as new."""
    with view._lock:
        view._inbox[Type.POSE] = (0.0, np.eye(4), np.zeros(3), 0.02, time.monotonic() - 60.0)
    view.update(0.0)
    a = Mirror(view).read()
    clock, host = pr.decode_json(a.last[Type.HELLO])["clock"], struct.unpack_from("<d", a.last[Type.POSE], 48)[0]
    assert abs(clock - time.monotonic()) < 5.0 and 59.0 < clock - host < 65.0


def test_window_follows_the_speed_of_the_link(monkeypatch):
    clock = [100.0]
    monkeypatch.setattr(live.time, "monotonic", lambda: clock[0])
    c = live.Client(None, [], [])

    def transfer(rate):
        """Keeps the window full for ten seconds, returns how long a new message would wait."""
        for _ in range(int(10 * rate / 65536)):
            while c.in_flight < c.window:
                c.seq += 1
                c.sent(65536)
            clock[0] += 65536 / rate
            c.on_ack(c.flight[0][0])
        return c.in_flight / rate

    assert transfer(250e3) < 0.6
    assert transfer(20e6) < 0.1 and c.window == live.WINDOW
    assert transfer(250e3) < 0.6


def test_changes_overtake_the_initial_transfer():
    c = live.Client(None, range(1000), [])
    c.changed.update(dict.fromkeys([900, 2000]))
    c.turn = 1
    assert [c.pop() for _ in range(3)] == [900, 2000, 0]
    c.changed.update(dict.fromkeys(range(3000, 9000)))
    c.turn = 4
    assert c.pop() == 1
    c.turn = 5
    assert c.pop() == 3000 and 900 not in c.missing


def test_trajectory_stays_short():
    backend, tr = MapBackend(), live.Trajectory(capacity=100)
    for x in np.arange(0, 200, 0.16):
        tr.add(backend, np.array([x, 0.0, 0.0]))
    assert 45 <= len(tr.xyz) <= 100 and tr.xyz[0, 0] == 0
    step = np.diff(tr.xyz[:, 0])
    assert step.min() > 0 and step.max() < 2.2 * tr.spacing and tr.xyz[-1, 0] > 200 - tr.spacing - 0.2


def test_replay_reports_a_broken_file():
    from realtime.visualization.demo import prefetch

    def items():
        yield 1
        raise OSError("broken")

    it = prefetch(items())
    assert next(it) == 1
    with pytest.raises(OSError):
        next(it)


def test_http_page_and_access_rules(view):
    with urllib.request.urlopen(view.url, timeout=5) as r:
        assert r.headers["Content-Type"].startswith("text/html") and "default-src 'none'" in r.headers["Content-Security-Policy"]
        page = r.read().decode()
    assert not re.search(r"https?://|@import|<script[^>]+src|<link[^>]+stylesheet", page)
    for headers, path in (({"Host": "evil.example"}, ""), ({"Origin": "http://evil.example"}, "ws"), ({}, "etc/passwd")):
        with pytest.raises(urllib.error.HTTPError) as e:
            urllib.request.urlopen(urllib.request.Request(view.url + path, headers=headers), timeout=5)
        assert e.value.code in (403, 404)


def test_close_does_not_wait_for_idle_connections(core):
    import socket

    view = live.LiveView(core, port=0)
    with socket.create_connection(("127.0.0.1", view.port)):
        time.sleep(0.1)
        start = time.monotonic()
        view.close()
        assert time.monotonic() - start < 3.0 and not view._thread.is_alive()
    view.update(0.0)          # late call from another thread: counted, not raised
    assert core.lat.summary()["events"]["live_view_error"] == 1


def test_port_in_use_is_reported(core, view):
    with pytest.raises(RuntimeError):
        live.LiveView(core, port=view.port)


def test_complete_stack_in_simulation():
    pytest.importorskip("mujoco")
    from realtime.simulation.closed_loop import ClosedLoop, RunConfig
    from realtime.simulation.world import SCENES

    sim = ClosedLoop(SCENES["crossing"](), RunConfig(0, 9.0, camera="forward"))
    view = live.LiveView(sim.core, port=0)
    try:
        a = Mirror(view)
        sim.every(0.05, 0.1, lambda: view.update(sim.robot.t))
        sim.run()
        a.read()
        assert set(a.kinds) >= set(Type) - {Type.DELETE}
        assert "live_view_error" not in sim.core.lat.summary()["events"]
        x, y, z = np.frombuffer(a.last[Type.POSE], "<f4", 3, 16)
        T = sim.core.body_pose_map()
        assert np.hypot(x - T[0, 3], y - T[1, 3]) < 0.2
        s = pr.decode_json(a.last[Type.STATUS])
        assert s["safety"] in ("ready", "active") and s["latency"]["lio"][3] > 20
        assert len(pr.decode_scene(a.last[Type.SCENE])["global_path"]) > 1
        assert (pr.decode_grid(a.last[Type.LOCAL_GRID])["state"] == 1).sum() > 1000
    finally:
        view.close()
