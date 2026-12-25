"""Time of one round of the search on larger maps. The rooms of the test map are repeated; `_look_around` and `_resolve` are the real ones."""
import time

import numpy as np

from realtime import _core
from realtime.runtime.search import SearchState
from realtime.semantic_memory.coverage import surfaces
from realtime.semantic_memory.objects import Match
from realtime.tests.conftest import run  # noqa: F401
from realtime.tests.test_search import CUP, Task


def clock(f, n=3):
    best = []
    for _ in range(n):
        t = time.perf_counter()
        f()
        best.append(time.perf_counter() - t)
    return 1e3 * float(np.median(best))


def test_time_of_a_round(run):
    k = Task(run, [("cup", CUP, 3)])
    s, m = k.s, k.m
    state0, esdf0, origin0 = s._snapshot()
    print("\nmap of the test room", state0.shape, "cells, free", int((state0 == 1).sum()), "origin", origin0, "robot", m.T_map_body()[:2, 3].round(2))
    # a floor with rooms of 5 x 5 m and doors of 1 m
    for rooms in ((3, 2), (6, 4), (10, 6), (14, 9)):
        w, h = rooms[0] * 100, rooms[1] * 100
        state = np.ones((h, w), np.uint8)
        state[::100] = state[:, ::100] = state[-1] = state[:, -1] = 2
        for i in range(rooms[1]):
            for j in range(1, rooms[0]):
                state[i * 100 + 40:i * 100 + 60, j * 100] = 1
        for i in range(1, rooms[1]):
            state[i * 100, 40:60] = 1
        rng = np.random.default_rng(0)
        for _ in range(rooms[0] * rooms[1] * 3):                     # furniture
            y, x = rng.integers(5, h - 20), rng.integers(5, w - 20)
            if not (state[y:y + 12, x:x + 12] == 2).any():
                state[y:y + 12, x:x + 12] = 2
        origin = m.T_map_body()[:2, 3] - np.array([2.4, 2.4])
        state[40:60, 40:60] = 1
        dt = clock(lambda: _core.distance_transform((state >= 2).astype(np.uint8)))
        esdf = np.maximum(0, (_core.distance_transform((state >= 2).astype(np.uint8)) - 0.5) * 0.05).astype(np.float32)
        s._snapshot = lambda include=(): (state, esdf, origin)
        walls = surfaces(state, origin, 0.05)
        m.things.looked.xy = np.zeros((0, 2)); m.things.looked.owner = np.zeros(0, np.int32); m.things.looked.t = np.zeros(0)
        keep = rng.random(len(walls)) < 0
        out = []
        for share in (0.0, 0.5, 0.97):
            near = np.argsort(np.linalg.norm(walls - m.T_map_body()[:2, 3], axis=1))[:int(share * len(walls))]     # what is near has been looked at
            m.things.looked.xy = np.zeros((0, 2)); m.things.looked.owner = np.zeros(0, np.int32); m.things.looked.t = np.zeros(0)
            m.things.looked.add(walls[near], 0, k.t)
            s.state = SearchState.EXPLORING
            out.append(clock(lambda: s._look_around(k.t)))
        z = [Match(1, np.array([origin[0] + 3.0 + 5 * i, origin[1] + 3.5, 0.0]), 0.3, 0.6, 3, 0.0) for i in range(min(6, rooms[0]))]
        r6, r1 = clock(lambda: s._resolve(z)), clock(lambda: s._resolve(z[:1]))
        print(f"{rooms[0] * 5} x {rooms[1] * 5} m, {state.size / 1e3:.0f} k cells: distance transform {dt:.0f} ms; _look_around with 0 / 50 / 97 % looked at {out[0]:.0f} / {out[1]:.0f} / {out[2]:.0f} ms; _resolve 6 things {r6:.0f} ms, 1 thing {r1:.0f} ms")
