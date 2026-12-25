"""What happens to the goal when a search ends without success? Real MapServer, GlobalPlanner, ObjectSearch, LocalNavigator."""
import numpy as np

from realtime.config import g1
from realtime.geometry import inv
from realtime.navigation.navigator import LocalNavigator
from realtime.runtime.messages import Report
from realtime.runtime.search import SearchState
from realtime.tests.conftest import run  # noqa: F401
from realtime.tests.test_search import Task


def test_not_found(run):
    k = Task(run, [])
    m, plan = k.m, k.m.planner
    real = plan.open_frontiers
    plan.open_frontiers, k.s.started = lambda *a: [], -np.inf                 # everything is explored
    for _ in range(60):
        k.go(0.5, "explore", [])
        if k.s.done:
            break
    print("\nsearch:", k.s.state.value, "log", k.s.log[-3:])
    print("goal of the planner after the end:", plan.goal, "| phrase in the guidance:", repr(m.guidance(k.t).phrase))

    def rounds(n):
        for _ in range(n):
            k.t += 0.5
            m.report = Report(k.t, plan.goal.id if plan.goal else 0, "explore")
            m.background(k.t)
    rounds(10)
    g = m.guidance(k.t)
    print("5 s later: path", g.path, "exhausted", plan.exhausted, "state of the search", k.s.state.value)
    # A door opens: a gap of 1.2 m in the outer wall at x = 14, unknown behind it. Nothing else changes.
    plan.open_frontiers = real
    before = [f.point.round(1).tolist() for f in real(__import__("realtime")._core.Grid(*(lambda s: (s[0], s[1], 0.05, s[2]))(k.s._snapshot())), m.T_map_body()[:2, 3])]
    print("frontiers that the room had anyway:", before[:4])
    rounds(6)
    g = m.guidance(k.t)
    print("after a frontier has appeared: search", k.s.state.value, "| goal", None if g.goal is None else (g.goal.id, g.goal.position), "| path", None if g.path is None else (len(g.path), g.path[0].round(2).tolist(), g.path[-1].round(2).tolist()))
    # And the local half walks along it.
    nav, p = LocalNavigator(g1.core_config().navigator), m.packet
    out = None
    T = p.T_odom_imu @ p.T_imu_body
    nav.accept(g)
    for n in range(12):
        out = nav.step(p.t + 0.1 * n, p.local, T, np.zeros(3), 0.05)
    print("local navigator:", out.mode.value, "command", np.round(out.command, 2).tolist(), "note", repr(out.note))


def test_the_other_ends(run):
    from realtime.tests.test_search import CUP
    k = Task(run, [("cup", CUP, 3)], silent_time=5.0)
    k.go(1.0), k.go(12.0, "arrived")
    print("\n", k.s.state.value, "goal", k.m.planner.goal)
