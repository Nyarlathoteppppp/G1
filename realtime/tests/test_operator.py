"""What an operator or another program asks for: too late, at a bad moment, or without sense. No simulation."""
import time
from types import SimpleNamespace

import numpy as np
import pytest

from realtime.config import g1
from realtime.geometry import make, rot
from realtime.runtime import contract
from realtime.runtime.links import Inbox, ask
from realtime.runtime.map_server import MapServer
from realtime.runtime.messages import Goal, Guidance, Report, ScanPacket
from realtime.runtime.processes import Mapping
from realtime.runtime.search import SearchState
from realtime.simulation.world import SCENES

from .conftest import feed

nan, inf = float("nan"), float("inf")


@pytest.fixture
def mapping():
    """Mapping processes without their loop."""
    made = []

    def start(prefix=None):
        m = Mapping(g1.core_config(), prefix=prefix or f"operator{time.monotonic_ns()}_")
        m.answers = []
        m.inbox.reply = lambda q, a: m.answers.append(a)
        made.append(m)
        return m
    yield start
    for m in made:
        m.close()


def test_a_request_is_dropped_when_nobody_waits_for_the_answer_any_more():
    """The operator was told that it had failed, and may be standing in front of the robot when it is carried out."""
    prefix = f"operator{time.monotonic_ns()}_"
    box = Inbox("busy", prefix)
    for what in ("goto", "arm", "cancel", "disarm"):
        with pytest.raises(TimeoutError):
            ask("busy", {"do": what}, 0.02, prefix)
    assert [m["do"] for m in box.poll()] == ["cancel", "disarm"]           # to stop is never too late
    box.close()


@pytest.mark.parametrize("x, y, yaw", [(nan, 0.0, None), (0.0, inf, None), (1e19, 0.0, None), (1e4, 1e4, None), (1.0, 0.5, nan)])
def test_goals_without_sense_are_refused(run, mapping, x, y, yaw):
    m = mapping()
    feed(m.map, run[1][:12])
    m._request({"do": "goto", "x": 2.0, "y": 0.5})
    m._request({"do": "goto", "x": x, "y": y, "yaw": yaw})
    assert [a["ok"] for a in m.answers] == [True, False] and m.map.planner.goal.id == 1


@pytest.mark.parametrize("cancelled", [False, True])
def test_the_task_of_a_dead_process_does_not_overrule_the_operator(run, mapping, cancelled):
    """It is taken over with the first scan. What the operator says before that comes later than the task."""
    prefix, T = f"operator{time.monotonic_ns()}_", make(rot("z", 0.3), [1.0, 2.0, 0.0])
    slot = contract.slot(contract.GUIDANCE, True, prefix=prefix)
    slot.write(Guidance(time.monotonic(), T, Goal(3, np.array([5.0, 0.5])), session=run[1][0].session, frame="abc").buffer())
    m = mapping(prefix)
    slot.close(leave=True)
    if cancelled:
        m._request({"do": "cancel"})
        assert m.answers.pop()["ok"]
    m._request({"do": "goto", "x": 1.0, "y": 0.5})
    assert not m.answers[-1]["ok"]                                         # the robot does not know yet where it is
    m._first_packet(run[1][0])
    m.map.on_packet(run[1][0])
    g = m.map.planner.goal
    assert (g and g.id) == (None if cancelled else 3) and m.map.frame == "abc"
    np.testing.assert_allclose(m.map.backend.T_map_odom, T, atol=1e-12)
    m._request({"do": "goto", "x": 1.0, "y": 0.5})
    assert m.answers[-1]["ok"]


@pytest.mark.parametrize("by", ["the operator", "a new odometry"])
def test_a_search_can_be_ended_before_the_detector_has_answered(run, mapping, by):
    m = mapping()
    s = feed(m.map, run[1][:12])
    s.look_with(SimpleNamespace(busy=True, poll=lambda: None))
    now = time.monotonic()
    search = s.find("cup", now)
    s.background(now + 0.1)
    assert search.state is SearchState.ASKING
    if by == "the operator":
        m._request({"do": "cancel"})
        assert m.answers[-1]["ok"]
    else:
        s.on_packet(ScanPacket(**{**run[1][12].__dict__, "session": 2.0}))
    for t in np.arange(0.2, 12.0, 0.4):
        s.background(now + t)
        assert s.planner.goal is None
    assert search.state is SearchState.CANCELLED


def test_a_new_task_does_not_inherit_the_troubles_of_an_old_one(run):
    """The local half counts how often it has given up. After a restart of its process it begins at zero again."""
    m = feed(MapServer(g1.core_config()), run[1][:12])
    first = m.planner.explore()
    for k, (replan, give_up) in enumerate(((0, 0), (0, 0), (5, 1), (6, 1))):
        m.report = Report(k, first.id, "explore", replan, give_up)
        m.background(10.0 + k)
    assert len(m.planner._visited) == 1                                                # given up once
    second = m.planner.explore()
    m.background(19.0)                                                                 # a direction is chosen before the local half answers
    assert m.planner._frontier is not None
    for k in range(3):
        m.report = Report(k, second.id, "explore", 0, 0)
        m.background(20.0 + k)
    assert m.planner.path is not None and not m.planner._visited


# ---- the simulated robot with real processes --------------------------------------------------------------
def test_a_simulated_robot_does_not_touch_the_channels_of_the_real_one(monkeypatch):
    """It would replace the sensors of the real robot and arm it."""
    live = pytest.importorskip("realtime.simulation.live_robot")
    with pytest.raises(ValueError):
        live.LiveRobot("office", prefix=contract.PREFIX)
    used = []

    def stub(*a, prefix, **kw):
        used.append(prefix)
        raise SystemExit
    monkeypatch.setattr(live, "LiveRobot", stub)
    with pytest.raises(SystemExit):
        live.main(["office"])
    assert used and used[0] != contract.PREFIX


@pytest.mark.parametrize("label, success", [("extinguisher", True), ("carton", False)])
def test_a_wrong_thing_is_not_a_success(label, success):
    live = pytest.importorskip("realtime.simulation.live_robot")
    world, T = SCENES["office"](), make(rot("z", 0.5), [1.0, -2.0, 0.1])
    at = next(np.asarray(i.center, float) for i in world.items if i.label == label)
    seen = T[:3, :3].T @ (at - T[:3, 3])                                               # in the frame of the map
    robot = SimpleNamespace(pose=lambda: at, contacts=[], collisions=[], fallen=False, t=60.0)
    r = live.LiveRobot.result(SimpleNamespace(
        world=world, robot=robot, find="extinguisher", T_true_map=T, errors=[], min_clearance=0.3, min_walker=inf, sessions=1, events=[],
        final={"mode": "arrived", "time_s": 60.0, "search": {"state": "found", "candidate": list(seen)}}))
    assert r["success"] is success
