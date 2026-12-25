"""Small checks: own place of `next_view` in a doorway, a refusal that outlives a confirmation, pictures that never get an answer, size of the status reply."""
import json
from types import SimpleNamespace

import numpy as np

from realtime import _core
from realtime.config import g1
from realtime.runtime.map_server import MapServer
from realtime.runtime.search import SearchState
from realtime.semantic_memory.coverage import CoverageConfig, next_view, surfaces
from realtime.sensors.camera_file import named_camera
from realtime.tests.conftest import run  # noqa: F401
from realtime.tests.test_search import CUP, Task, found


def test_own_place(run):
    n, cell = 160, 0.05
    state = np.ones((n, n), np.uint8)
    state[[0, -1]] = state[:, [0, -1]] = 2
    state[80:83] = 2
    state[80:83, 70:89] = 1                                                    # door of 0.95 m at x = 3.5 ... 4.45
    esdf = np.maximum(0, (_core.distance_transform((state >= 2).astype(np.uint8)) - 0.5) * cell).astype(np.float32)
    here = np.array([3.97, 4.07])
    travel = _core.cost_to_go(_core.Grid(state, esdf, cell, np.zeros(2)), here[None], np.zeros(1, np.float32))
    walls = surfaces(state, np.zeros(2), cell)
    unseen = walls[(walls[:, 1] > 4.2) & (walls[:, 1] < 7.0) & (walls[:, 0] < 0.1)]
    v = next_view(unseen, state, esdf, np.zeros(2), cell, travel, here, np.pi / 2, 0.0, 1.2, _core.ColorMap(g1.core_config().color), CoverageConfig())
    x, y = np.floor(v.position / cell).astype(int)
    print(f"\nrobot in a 0.95 m door at {here}: next view from {v.position}, turn of {abs(v.yaw - np.pi / 2):.2f} rad, clearance there {esdf[y, x]:.2f} m, required for other places {CoverageConfig().clearance} m")


def test_refusal_stays(run):
    k = Task(run, [("cup", CUP, 3)])
    k.m.things.refused.add((1, "cup"))                                         # an earlier check went wrong, for example because somebody stood in front
    k.m.planner.open_frontiers, k.s.started = lambda *a: [], -np.inf
    k.go(1.0)
    print("\nfirst pass:", k.s.state.value)
    k.m.planner.exhausted = True
    k.go(1.0)
    print("last chance:", k.s.state.value)
    k.go(1.0, "arrived")
    k.go(4.0, "arrived", [("cup", CUP)])
    print("end of the first task:", k.s.state.value, "refused is still", k.m.things.refused)
    from realtime.semantic_memory.coverage import surfaces as sf
    s2 = k.m.find("cup", k.t)
    k.s = s2
    k.go(1.0)
    print("next task for the same thing:", s2.state.value, "(approaching would be right)")


def test_waiting(run):
    m = MapServer(g1.core_config())
    m.look_with(SimpleNamespace(busy=False, submit=lambda *a: True, poll=lambda: None))
    m.semantics.eager = True
    cam, image = named_camera("forward", (640, 480)), np.full((480, 640, 3), 120, np.uint8)
    for p in run[1]:
        m.on_packet(p)
        m.offer_image(0, cam, image, p.t - 0.05)
        m.background(p.t)
    w = m.semantics._waiting
    held = sum((x.view.image.base.nbytes if x.view.image.base is not None else x.view.image.nbytes) for x in w.values())
    print(f"\n{m.semantics.pictures} pictures without an answer: {len(w)} still kept, {held / 1e6:.1f} MB ({held / max(1, len(w)) / 1e6:.2f} MB each)")


def test_status(run):
    k = Task(run, [("cup", CUP, 3)])
    line = "looking at 2.7 m of surface from (8.23, 0.73), 0.49 m/s, 54% seen"
    for n in (100, 400, 700, 800, 1000):
        k.s.log = [(1000.0 + i, line) for i in range(n)]
        print(n, "notes:", len(json.dumps({"ok": True, "seen": {**k.s.status(), "log": k.s.log}}, ensure_ascii=False).encode()), "bytes; the client reads 65536")
