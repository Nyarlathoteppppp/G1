"""What an operator or another program asks for: too late, at a bad moment, or without sense. No simulation."""
import json
import os
import signal
import subprocess
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from realtime.config import g1
from realtime.geometry import make, rot
from realtime.runtime import app, contract
from realtime.runtime.links import Inbox, ask
from realtime.runtime.map_server import MapServer
from realtime.runtime.messages import Goal, Guidance, Report, ScanPacket
from realtime.runtime.processes import Control, ControlConfig, Mapping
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


def test_status_fits_into_one_message_after_a_long_search(run, mapping):
    m = mapping()
    feed(m.map, run[1][:5])
    m.map.look_with(SimpleNamespace(busy=True, poll=lambda: None))
    m.map.find("cup", 0.0).log.extend((float(i), "looking at 3.2 m of surface from (1.00, 2.00), 0.31 m/s, 80% seen") for i in range(5000))
    m._request({"do": "status"})
    assert m.answers[-1]["search"]["log"][-1][0] == 4999.0 and len(json.dumps(m.answers[-1], ensure_ascii=False).encode()) < 16000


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


def test_goals_far_beyond_the_map_are_refused(run, mapping):
    """The planner needs a grid that reaches the goal, and meanwhile the mapping process answers nobody."""
    m = mapping()
    feed(m.map, run[1][:12])
    for x, ok in ((90.0, True), (150.0, False), (-3000.0, False)):
        m._request({"do": "goto", "x": x, "y": 0.5})
        assert m.answers[-1]["ok"] is ok, x
    m.map.background(time.monotonic())
    assert m.map.grid.state.size < 3e6


def test_a_goal_never_has_a_number_that_the_local_half_knows(run, mapping):
    """It would take the new goal for the one at which it has arrived, and stay there."""
    m = mapping()
    slot = contract.slot(contract.REPORT, True, prefix=m.report.prefix)
    slot.write(Report(time.monotonic(), 7, "arrived", 0, 0).buffer())
    m.step()
    feed(m.map, run[1][:12])
    m._request({"do": "goto", "x": 1.0, "y": 0.5})
    assert m.answers[-1]["goal"] == 8
    slot.close()


@pytest.mark.parametrize("path", ["", "live"])
def test_a_map_needs_a_place(run, mapping, path):
    """The directory of the mapping process is not the one in which the operator is."""
    m = mapping()
    feed(m.map, run[1][:12])
    m._request({"do": "save", "path": path})
    assert not m.answers[-1]["ok"] and not m._jobs


def test_arming_is_answered_with_what_it_has_done():
    c = Control(g1.core_config(), ControlConfig(), f"operator{time.monotonic_ns()}_")
    answers = []
    c.inbox.reply = lambda q, a: answers.append(a)
    c._operator({"do": "arm"}, 10.0)
    c.front.safety._healthy_since = 5.0
    c._operator({"do": "arm"}, 10.0)
    assert [(a["ok"], a["armed"]) for a in answers] == [(False, False), (True, True)]
    c.close()


# ---- processes --------------------------------------------------------------------------------------------
def test_a_second_program_leaves_the_channels_of_the_first_alone():
    """It would replace them, and remove them when it ends. The first one would then neither see nor hear, not even `disarm`."""
    prefix = f"operator{time.monotonic_ns()}_"
    c = Control(g1.core_config(), ControlConfig(), prefix)
    before = os.stat(c.inbox.path).st_ino
    with pytest.raises(SystemExit):
        Control(g1.core_config(), ControlConfig(), prefix)
    assert os.stat(c.inbox.path).st_ino == before and Path(f"/dev/shm/{prefix}{contract.COMMAND}").exists()
    c.close()
    Control(g1.core_config(), ControlConfig(), prefix).close()             # the next one may


def test_the_program_cannot_be_started_twice(monkeypatch):
    prefix = f"operator{time.monotonic_ns()}_"
    started = []
    monkeypatch.setattr(app.Child, "start", lambda self: started.append(self.name))
    monkeypatch.setattr(app, "_stop_event", lambda: SimpleNamespace(wait=lambda t: started and app.main(["run", "--prefix", prefix])))
    with pytest.raises(SystemExit):
        app.main(["run", "--prefix", prefix])
    assert started == ["control", "mapping"]


@pytest.mark.parametrize("why", ["the parent was killed", "the terminal was closed"])
def test_nothing_goes_on_without_the_operator(why):
    """Nobody could stop or restart these processes any more."""
    prefix = f"operator{time.monotonic_ns()}_"
    code = (f"import sys, time; sys.path.insert(0, {app.ROOT!r}); from realtime.runtime.app import Child; "
            f"c = Child('control', ['realtime.runtime.app', 'control', '--prefix', {prefix!r}]); c.start(); print(c.process.pid, flush=True); time.sleep(60)")
    parent = subprocess.Popen([sys.executable, "-I", "-c", code], stdout=subprocess.PIPE, text=True)
    pid, command = int(parent.stdout.readline()), Path(f"/dev/shm/{prefix}{contract.COMMAND}")

    def wait(done, seconds):
        end = time.monotonic() + seconds
        while not done() and time.monotonic() < end:
            time.sleep(0.05)
        return done()

    def answers():
        try:
            return ask("control", {"do": "status"}, 0.5, prefix)["ok"]
        except (OSError, TimeoutError):
            return False
    try:
        assert wait(answers, 40.0)
        parent.kill() if why == "the parent was killed" else os.kill(pid, signal.SIGHUP)
        assert wait(lambda: not command.exists(), 5.0)                     # it has ended in good order
    finally:
        parent.kill(), parent.wait()
        try:
            os.kill(pid, signal.SIGKILL)
        except ProcessLookupError:
            pass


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
