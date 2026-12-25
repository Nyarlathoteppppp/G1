"""Finding 3: the gate is closed while a search runs. Real MapServer, ObjectSearch, GlobalPlanner and LocalNavigator, the robot stands. The operator arms again after a while."""
import time

import numpy as np

from realtime.config import g1
from realtime.navigation.navigator import LocalNavigator
from realtime.runtime.messages import Report
from realtime.runtime.search import SearchState, Seen
from realtime.semantic_memory.coverage import surfaces
from realtime.tests.conftest import run  # noqa: F401
from realtime.tests.test_search import CUP, Task, found


def stand(k, seconds, until=lambda: False, wall=110.0):
    m, nav = k.m, LocalNavigator(g1.core_config().navigator)
    p, end, n, start, last, out = m.packet, k.t + seconds, 0, time.time(), None, []
    T = p.T_odom_imu @ p.T_imu_body
    while k.t < end and not k.s.done and time.time() - start < wall and not until():
        k.t += 0.1
        n += 1
        nav.accept(m.guidance(k.t))
        o = nav.step(k.t, p.local, T, np.zeros(3), 0.1, None, np.zeros(3))
        m.report = Report(k.t, nav.goal.id if nav.goal else 0, nav.mode.value, nav.replan, nav.give_up, safety="latched", reasons=["manual_takeover"], note=o.note)
        now = (nav.goal.id if nav.goal else 0, nav.mode.value)
        if now != last and nav.mode.value == "failed":
            out.append((round(k.t - k.s.started, 1), *now))
        last = now
        if n % 2 == 0:
            m.background(k.t)
    return out


def test_known(run):
    k = Task(run, [("cup", CUP, 5)])
    f = stand(k, 150.0, lambda: len(k.s.ruled_out) > 0 or len(k.s.postponed) > 0)
    print(f"\n3a. known cup, gate latched, the robot stands: after {k.t - k.s.started:.0f} s", k.s.log[-2:], "failed", f)
    print("    distance robot - cup", np.linalg.norm(k.m.T_map_body()[:2, 3] - np.array(CUP[:2])).round(2), "| candidates now (first pass)", k.s._candidates(0.25))


def test_unseen(run):
    k = Task(run)
    looked, m = k.m.things.looked, k.m
    walls = surfaces(m.grid.state, m.grid.origin, m.grid.cell)
    left = walls[(walls[:, 1] > 3.5) & (walls[:, 0] > 2) & (walls[:, 0] < 10)]       # one wall has not been in a picture
    looked._set(*(a[~np.isin(np.floor(looked.xy / 0.05) @ [1e4, 1], np.floor(left / 0.05) @ [1e4, 1])] for a in (looked.xy, looked.owner, looked.t)))
    m.planner.open_frontiers = lambda *a: []
    state, _, o = k.s._snapshot()
    before = len(surfaces(state, o, 0.05, looked.mask(state.shape, o)))
    k.go(0.6)
    print("\n3b.", k.s.state.value, k.s.log[-1], "robot", m.T_map_body()[:2, 3].round(2), "goal", m.planner.goal.position.round(2))
    n0, first = len(looked), k.s._view
    f = stand(k, 100.0, lambda: k.s._view is not first)
    after = len(surfaces(state, o, 0.05, looked.mask(state.shape, o)))
    print(f"    after {k.t - k.s.started:.0f} s without a single picture and without a step: failed {f}, cells marked as looked at {len(looked) - n0}, unseen surface {before * 0.05:.1f} m -> {after * 0.05:.1f} m, pictures {len(m.semantics.seen)}")
    print("    log", k.s.log)
