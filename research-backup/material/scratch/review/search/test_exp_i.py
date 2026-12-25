"""The robot has reached a viewing or standing place but cannot finish its turn (the gate says `turn_blocked`, or it is closed). How long does the search wait?"""
import time

import numpy as np

from realtime.config import g1
from realtime.geometry import yaw_of
from realtime.navigation.navigator import LocalNavigator
from realtime.runtime.messages import Report
from realtime.runtime.search import SearchState
from realtime.semantic_memory.coverage import ViewPlace
from realtime.tests.conftest import run  # noqa: F401
from realtime.tests.test_search import CUP, Task


def stand(k, seconds, wall=60.0):
    m, nav = k.m, LocalNavigator(g1.core_config().navigator)
    p, end, n, notes, start = m.packet, k.t + seconds, 0, {}, time.time()
    T = p.T_odom_imu @ p.T_imu_body
    while k.t < end and not k.s.done and time.time() - start < wall:
        k.t += 0.1
        n += 1
        nav.accept(m.guidance(k.t))
        out = nav.step(k.t, p.local, T, np.zeros(3), 0.1, None, np.zeros(3))
        notes[(nav.mode.value, out.note)] = notes.get((nav.mode.value, out.note), 0) + 1
        m.report = Report(k.t, nav.goal.id if nav.goal else 0, nav.mode.value, nav.replan, nav.give_up, safety="active", reasons=["turn_blocked"], note=out.note)
        if n % 2 == 0:
            m.background(k.t)
    return notes, out


def test_final_turn(run):
    for state in (SearchState.SCANNING, SearchState.APPROACHING):
        k = Task(run, [("cup", CUP, 3)])
        k.go(1.0)
        k.m.planner.open_frontiers = lambda *a: []
        here, yaw = k.m.T_map_body()[:2, 3].copy(), yaw_of(k.m.T_map_body())
        if state is SearchState.SCANNING:
            k.m.things.remove([1])
            k.s._view = ViewPlace(here, yaw + 1.5, 2.0, 0.5, np.array([[13.9, 1.0], [13.9, 1.2]]))
            k.m.things.looked._set(*(a[k.m.things.looked.xy[:, 0] < 13.0] for a in (k.m.things.looked.xy, k.m.things.looked.owner, k.m.things.looked.t)))
            k.s.target = None
        k.s.goal_id = k.m.planner.go_to(here, yaw + 1.5, "cup", again=True).id
        k.s._to(k.t, state)
        t0 = k.t
        notes, out = stand(k, 900.0)
        print(f"\n{state.value}: after {k.t - t0:.0f} simulated seconds at the same place the search is still {k.s.state.value}, goal {k.s.goal_id}, last command {np.round(out.command, 2)}, navigator {notes}")
