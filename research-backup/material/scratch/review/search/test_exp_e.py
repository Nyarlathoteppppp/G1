"""The robot may not move (gate closed: not armed, or a person has taken over). Real MapServer, ObjectSearch, GlobalPlanner and LocalNavigator; the robot stands."""
import time

import numpy as np

from realtime.config import g1
from realtime.navigation.navigator import LocalNavigator
from realtime.runtime.messages import Report
from realtime.runtime.search import SearchState, Seen
from realtime.simulation.detector import word_vector
from realtime.tests.conftest import run  # noqa: F401
from realtime.tests.test_search import CUP, Task, found


def stand(k, seconds, pictures=True, limit=100.0):
    """The gate lets nothing through. The report says so, like FrontEnd.report does."""
    m = k.m
    nav = LocalNavigator(m.cfg.navigator if hasattr(m.cfg, "navigator") else g1.core_config().navigator)
    p, end, n, modes, wall = m.packet, k.t + seconds, 0, [], time.time()
    T_body = p.T_odom_imu @ p.T_imu_body
    while k.t < end and not k.s.done and time.time() - wall < limit:
        k.t += 0.1
        n += 1
        nav.accept(m.guidance(k.t))
        out = nav.step(k.t, p.local, T_body, np.zeros(3), 0.1, None, np.zeros(3))
        m.report = Report(k.t, nav.goal.id if nav.goal else 0, nav.mode.value, nav.replan, nav.give_up, safety="latched", reasons=["manual_takeover"], note=out.note)
        if not modes or modes[-1][1:] != (nav.goal.id if nav.goal else 0, nav.mode.value):
            modes.append((round(k.t - k.s.started, 1), nav.goal.id if nav.goal else 0, nav.mode.value))
        if n % 2 == 0:
            if pictures and n % 10 == 0:
                m.semantics.seen.append(Seen(k.t - 0.1, np.zeros((0, 3)), found()))
            m.background(k.t)
    return modes


def test_known_thing(run):
    k = Task(run, [("cup", CUP, 3)])
    modes = stand(k, 420.0)
    print(f"\n--- the cup is known, the robot never moves: {k.s.state.value} after {k.t - k.s.started:.0f} s")
    for row in k.s.log:
        print("   ", row)
    print("    ruled out", [(i, w) for i, _, w in k.s.ruled_out], "postponed", [(i, w) for i, _, w in k.s.postponed])
    print("    modes", [m for m in modes if m[2] in ("failed", "arrived")])


def test_unknown_thing(run):
    k = Task(run)
    looked = k.m.things.looked
    looked._set(looked.xy[:0], looked.owner[:0], looked.t[:0])              # nothing has been looked at
    n0 = len(looked)
    modes = stand(k, 420.0)
    print(f"\n--- nothing is known, the robot never moves: {k.s.state.value} after {k.t - k.s.started:.0f} s; surface cells marked as looked at: {n0} -> {len(looked)}, share {k.s.looked_at:.0%}")
    for row in k.s.log:
        print("   ", row)
    print("    modes", [m for m in modes if m[2] in ("failed", "arrived")])
