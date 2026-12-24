"""Maps that outlive a process: on disk, beside the running one, and after a crash. Synthetic data only."""
import os
import shutil
import subprocess
import sys
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from realtime.config import g1
from realtime.geometry import inv, make, rot
from realtime.mapping.backend import MapBackend
from realtime.runtime import app, contract, map_files
from realtime.runtime.map_files import INDEX, read_index
from realtime.runtime.map_server import MapServer
from realtime.runtime.messages import Guidance, ScanPacket, pack
from realtime.runtime.processes import Mapping
from realtime.runtime.stored import COLOR, load_maps
from realtime.sensors.camera_file import named_camera, save_camera

D2, D3 = make(rot("z", 0.7), [2.0, -1.0, 0.1]), make(rot("z", -1.9), [-6.0, 3.0, -0.2])


def again(packets, D, session):
    """Scans of the same walk, but the odometry starts somewhere else and looks another way."""
    return [ScanPacket(**{**p.__dict__, "session": session, "T_odom_imu": D @ p.T_odom_imu, "cleared": p.cleared[:0]}) for p in packets]


def quick(packets, server=None):
    """Without loop closures and planning, which play no part here."""
    server = server or MapServer(g1.core_config())
    for p in packets:
        server.on_packet(p)
    return server


def where(server, packet, D):
    """Error of the robot's place in the frame of the first map, whose odometry frame is that of the recorded walk [m]."""
    return float(np.linalg.norm((server.backend.T_map_odom @ D @ packet.T_odom_imu - packet.T_odom_imu)[:3, 3]))


def same_place(a, b):
    """Share of the voxels of a that have one of b within 6 cm."""
    from scipy.spatial import cKDTree

    return float((cKDTree(b).query(a)[0] < 0.06).mean())


@pytest.fixture(scope="module")
def office(run, tmp_path_factory):
    path = tmp_path_factory.mktemp("maps") / "office"
    quick(run[1][:45]).save(path)
    return path


@pytest.fixture
def lost(run, office, tmp_path):
    """A run that began beside the office map and died before the robot was recognised in it: the directory of its autosave."""
    m = quick(again(run[1][45:60], D2, 2.0), MapServer.load(g1.core_config(), office))
    m.storage(tmp_path / "live", everything=True)()
    return tmp_path / "live"


def frames(path):
    c = g1.core_config()
    return [s.frame for s in load_maps(path, c.color, c.backend)[1]]


# ---- which frame ------------------------------------------------------------------------------------------
@pytest.mark.parametrize("office_first", [True, False])
def test_coordinates_keep_their_meaning_whichever_map_is_recognised_last(run, office, lost, office_first):
    packets, (frame,) = run[1], frames(office)
    m = quick(again(packets[60:75], D3, 3.0), MapServer.load(g1.core_config(), lost, own=True))
    assert not m.joined and len(m.stored) == 2
    old, begun = sorted(m.stored, key=lambda s: s.frame != frame)
    if office_first:
        m.join(old, inv(D3))
        assert m.joined and m.frame == frame and m.stored == [begun]        # one map is still waiting, but coordinates are good
        goal = m.planner.go_to([2.0, 0.5])
        m.join(begun, D2)
        np.testing.assert_allclose(goal.position, [2.0, 0.5])               # nothing moves under the robot
    else:
        m.join(begun, D2 @ inv(D3))
        assert not m.joined and m.frame == begun.frame                      # known, but not to the operator
        m.join(old, inv(D2))
    assert m.joined and m.frame == frame and not m.stored and where(m, packets[74], D3) < 1e-6
    all_, one = m.color.extract()["xyz"], quick(packets[:75]).color.extract()["xyz"]
    assert same_place(all_, one) > 0.98 and same_place(one, all_) > 0.98    # everything lies where one long walk puts it
    assert np.isfinite(m.backend.relative_sigma()).all()                    # and is one connected graph


def test_the_map_put_aside_first_gives_the_frame(run):
    """Without a stored map coordinates refer to the map that the run has begun with, also after the odometry has restarted twice."""
    packets = run[1]
    m = quick(packets[:30])
    first = m.frame
    quick(again(packets[30:45], D2, 2.0) + again(packets[45:60], D3, 3.0), m)
    assert [s.frame == first for s in m.stored] == [True, False] and not m.joined
    m.join(m.stored[1], D2 @ inv(D3))
    assert not m.joined
    m.join(m.stored[0], inv(D2))
    assert m.joined and m.frame == first and where(m, packets[59], D3) < 1e-6


def test_a_robot_that_has_not_walked_yet_keeps_its_frame(run):
    m = quick(run[1][:3])
    first = m.frame
    assert not m.backend.keyframes
    quick(again(run[1][3:6], D2, 2.0), m)
    assert [s.frame for s in m.stored] == [first] and len(m.stored[0].backend.keyframes) == 1 and not m.joined


# ---- searching takes seconds in a large map ----------------------------------------------------------------
class Slow:
    """Stands for a stored map in which a search takes as long as the test wants."""

    def __init__(self, answer, frame="x"):
        self.frame, self.answer, self.library, self.go, self.forgotten, self.looks = frame, answer, None, threading.Event(), 0, 0

    def look(self, now, cloud, T):
        self.looks += 1
        assert self.go.wait(10.0)
        if isinstance(self.answer, Exception):
            raise self.answer
        return self.answer

    def forget(self):
        self.forgotten += 1


@pytest.fixture
def searching(run):
    """A server that searches in another thread, and has just begun to."""
    m, pool, joined = quick(run[1][:30]), ThreadPoolExecutor(1), []
    m.submit, m.join = pool.submit, lambda s, T: joined.append((s, T)) or m.stored.remove(s)
    yield m, joined
    pool.shutdown()


def finish(m, s, now):
    s.go.set()
    m.submit(lambda: None).result()                                         # the search has ended
    m.background(now)


def test_the_map_grows_while_an_old_one_is_searched(run, searching):
    m, joined = searching
    m.stored = [Slow(D2)]
    start = time.monotonic()
    for k in range(5):
        m.background(100.0 + k)
        m.on_packet(run[1][30 + k])
    assert time.monotonic() - start < 5.0 and m.stored[0].looks == 1 and not joined
    s = m.stored[0]
    finish(m, s, 110.0)
    assert joined[0][0] is s and not m.stored


def test_a_loop_closure_during_a_search_changes_nothing(searching):
    """A robot that goes about in its own map closes loops all the time. A search that takes longer must come to an end, too."""
    m, joined = searching
    m.stored = [Slow(D2)]
    s, shift = m.stored[0], make(rot("z", 0.02), [0.2, 0.0, 0.0])
    m.background(100.0)
    m.on_corrections(m.backend.move(shift))
    finish(m, s, 101.0)
    np.testing.assert_allclose(joined[0][1], D2 @ inv(shift), atol=1e-12)            # the same place in the room


def test_the_answer_for_another_odometry_is_dropped(run, searching):
    m, joined = searching
    m.stored = [Slow(D2)]
    s = m.stored[0]
    m.background(100.0)
    quick(again(run[1][31:45], np.eye(4), 2.0), m)
    assert not s.forgotten                                                  # not while the other thread works with it
    finish(m, s, 101.0)
    assert not joined and s.forgotten and s in m.stored


def test_a_map_that_cannot_be_searched_is_left_alone(run, searching, capfd):
    m, joined = searching
    bad, good = Slow(RuntimeError("nobody has thought of this")), Slow(D2, "y")
    m.stored = [bad, good]
    good.go.set()
    for k in range(6):
        m.background(100.0 + 2 * k)
        finish(m, bad, 101.0 + 2 * k)
    assert bad.looks == 1 and [s for s, _ in joined] == [good] and m.stored == [bad] and "nobody has thought of this" in capfd.readouterr().err


# ---- the directory ----------------------------------------------------------------------------------------
def test_no_save_loses_a_map(run, office, tmp_path):
    """Two runs that end before the robot is recognised are stored beside the map, and not on top of it."""
    path = shutil.copytree(office, tmp_path / "office")
    known = set(frames(path))
    for k, D in enumerate((D2, D3)):
        m = quick(again(run[1][45 + 10 * k:55 + 10 * k], D, 2.0 + k), MapServer.load(g1.core_config(), path))
        m.save(path)
        known.add(m.frame)
        assert set(frames(path)) == known and len(frames(path)) == 2 + k
    home, maps = load_maps(path, g1.core_config().color, g1.core_config().backend)
    assert home == frames(office)[0] and {s.library for s in maps} == {path}


def test_maps_kept_elsewhere_are_not_copied_into_a_new_place(run, office, tmp_path):
    """Somebody maps another building while the office map is loaded. Its coordinates count there, not those of the office."""
    m = quick(again(run[1][45:60], D2, 2.0), MapServer.load(g1.core_config(), office))
    m.save(tmp_path / "lab")
    n = MapServer.load(g1.core_config(), tmp_path / "lab")
    assert [s.frame for s in n.stored] == [m.frame] and n.home == m.frame
    # The state for a restart is different: it has to go on where the process has stopped.
    m.storage(tmp_path / "live", everything=True)()
    n = MapServer.load(g1.core_config(), tmp_path / "live", own=True)
    assert [(s.frame, s.library) for s in n.stored] == [(m.frame, None), (frames(office)[0], office)] and n.home == frames(office)[0]


def test_directories_never_refer_to_each_other(run, office, lost, tmp_path, monkeypatch):
    """Office, run and autosave in the order that once made two maps name each other and be loaded for ever."""
    load, count = MapBackend.load.__func__, []

    def counted(cls, *a):
        count.append(a[0])
        assert len(count) < 20
        return load(cls, *a)
    monkeypatch.setattr(MapBackend, "load", classmethod(counted))
    m = quick(again(run[1][60:70], D3, 3.0), MapServer.load(g1.core_config(), lost, own=True))
    old = next(s for s in m.stored if s.library)
    m.join(old, inv(D3))
    m.save(tmp_path / "office")
    m.storage(lost, everything=True)()
    for path in (tmp_path / "office", lost):
        assert len(frames(path)) == 2
        assert all(not os.path.isabs(e["name"]) and (path / e["name"] / "grid.npz").exists() for e in read_index(path)["maps"])


def test_a_map_put_aside_survives_until_it_is_joined(run, tmp_path, monkeypatch):
    """Given by a relative path, stored by an absolute one."""
    monkeypatch.chdir(tmp_path)
    m = quick(run[1][:30])
    quick(again(run[1][30:45], D2, 2.0), m).save("office")
    m = quick(again(run[1][45:55], D3, 3.0), MapServer.load(g1.core_config(), "office"))
    first, second = m.home, next(s for s in m.stored if s.frame != m.home)
    m.join(second, D2 @ inv(D3))
    m.save(tmp_path / "office")
    assert sorted(frames("office")) == sorted([first, second.frame])
    m.join(m.stored[0], inv(D2))
    m.save(tmp_path / "office")
    assert frames("office") == [first] and len(list((tmp_path / "office").iterdir())) == 2       # nothing else is left there


def test_a_writer_killed_at_any_moment_leaves_a_whole_map(run, tmp_path, monkeypatch):
    """One step more is allowed each time. Whatever has been done by then, the directory holds the old map or the new one."""
    class Killed(BaseException):
        pass

    def only(calls, real):
        def f(*a, **kw):
            if next(calls, None) is None:
                if real is savez:
                    Path(a[0]).write_bytes(b"PK\x03\x04 half of a file")
                raise Killed
            return real(*a, **kw)
        return f

    m, savez, replace = quick(run[1][:20]), np.savez_compressed, Path.replace
    m.save(tmp_path / "a")
    old, new = len(m.color), len(quick(run[1][20:45], m).color)
    write, found = m.storage(tmp_path / "a", everything=True), []
    while not found or found[-1] == old:
        calls = iter(range(len(found)))
        with monkeypatch.context() as c:
            c.setattr(np, "savez_compressed", only(calls, savez))
            c.setattr(Path, "replace", only(calls, replace))
            try:
                write()
            except Killed:
                pass
        found.append(len(MapServer.load(g1.core_config(), tmp_path / "a").stored[0].color))
        assert len(found) < 30
    assert found[-1] == new and len(found) > 5


def test_a_map_without_a_place_is_not_waited_for(tmp_path):
    MapServer(g1.core_config()).save(tmp_path / "a")
    n = MapServer.load(g1.core_config(), tmp_path / "a")
    assert n.joined and not n.stored


def test_the_last_steps_are_stored_and_the_running_map_does_not_notice(run, tmp_path):
    m = quick(run[1][:44])
    before = len(m.backend.keyframes), len(m.backend.edges), len(m.backend._parts), len(m.grid.patches), m.grid.version
    assert before[2] > 0                                                    # a keyframe is open
    m.save(tmp_path / "a")
    assert before == (len(m.backend.keyframes), len(m.backend.edges), len(m.backend._parts), len(m.grid.patches), m.grid.version)
    s = MapServer.load(g1.core_config(), tmp_path / "a").stored[0]
    assert len(s.backend.keyframes) == before[0] + 1 == len(s.backend.edges) + 1 == len(s.grid.patches)
    assert s.color.extract()["owner"].max() == before[0]


# ---- joining ----------------------------------------------------------------------------------------------
def test_what_a_missing_keyframe_owns_stays_with_the_stored_map(run, office):
    """A picture that came after the last scan, or a map of an older version. The next keyframe of the robot must not get it."""
    m = quick(again(run[1][45:60], D2, 2.0), MapServer.load(g1.core_config(), office))
    s = m.stored[0]
    v, next_ = s.color.extract(), len(s.backend.keyframes)
    s.color.load(*(v[k] for k in COLOR[:-1]), np.full(len(v["owner"]), next_, np.int32))
    s.things.looked.add(np.array([[1.0, 1.0]]), next_, 0.0)
    m.join(s, inv(D2))
    assert max(m.color.extract()["owner"].max(), m.things.looked.owner.max()) < len(m.backend.keyframes)


def test_a_joined_map_is_tied_where_the_robot_was_recognised():
    """Two maps, one after the other. The second one must not hang on the first: the robot has just been seen in the second."""
    pts = np.random.default_rng(0).uniform(-3, 3, (300, 3)).astype(np.float32)

    def walk(n, y):
        b = MapBackend()
        for t in range(n):
            b.add_scan(float(t), make(None, [1.1 * t, y, 0]), pts)
        b.close_keyframe(float(n))
        return b
    b, first, second = walk(4, 0.0), walk(4, 0.1), walk(4, -0.4)
    for o in (first, second):
        n = b.join(o)
        i, j = b.edges[-1][:2]
        assert {b.keyframes[i].id >= n, b.keyframes[j].id >= n} == {True, False}
        assert np.isfinite(b.relative_sigma()).all()


def test_a_scan_that_is_not_trusted_gives_no_place(run):
    """The odometry slides along a corridor. The local map has slid with it and no longer belongs to the last keyframe."""
    m = quick(run[1][:30])
    p = run[1][30]
    m.on_packet(ScanPacket(**{**p.__dict__, "trusted": False, "T_odom_imu": make(None, [0.8, 0, 0]) @ p.T_odom_imu}))
    kf = m._add_patch(m.backend.close_keyframe(p.t))
    assert kf is m.backend.keyframes[-1] and kf.id not in m.grid.patches
    m.stored = [SimpleNamespace(frame="x", look=lambda *a: pytest.fail("the place is not known well enough"))]
    m._recognise(1e9)


def test_a_place_without_walls_is_not_looked_up():
    rng = np.random.default_rng(1)
    floor = np.column_stack([rng.uniform(-10, 10, (4000, 2)), np.full(4000, -1.2)]).astype(np.float32)
    b = MapBackend()
    for t in range(4):
        b.add_scan(float(t), make(None, [1.1 * t, 0, 0]), floor)
    assert b.keyframes and not b.relocalize(floor, np.eye(4)).ok


# ---- processes --------------------------------------------------------------------------------------------
@pytest.fixture
def mapping():
    """Mapping processes without their loop."""
    made = []

    def start(prefix=None, **kw):
        made.append(Mapping(g1.core_config(), prefix=prefix or f"stored{time.monotonic_ns()}_", **kw))
        made[-1].answers = []
        made[-1].inbox.reply = lambda q, a: made[-1].answers.append(a)
        return made[-1]
    yield start
    for m in made:
        m.close()


def test_one_map_that_is_never_recognised_does_not_stop_the_work(run, lost, mapping):
    m = mapping(resume=str(lost), autosave=str(lost), autosave_period=0.0)
    quick(again(run[1][60:70], D3, 3.0), m.map)
    m._request({"do": "goto", "x": 2.0, "y": 0.5})
    assert not m.answers[-1]["ok"]                                          # coordinates of the office are not known yet
    m._request({"do": "goto", "x": 2.0, "y": 0.5, "here": True})
    assert m.answers[-1]["ok"] and m.map.planner.goal.position[0] == 2.0
    m.map.join(next(s for s in m.map.stored if s.library), inv(D3))
    m._request({"do": "goto", "x": 1.0, "y": 0.5})
    assert m.answers[-1]["ok"] and len(m.map.stored) == 1 and m.status()["localised"]
    keyframes = len(m.map.backend.keyframes)
    until(m, lambda: m.lat.events("stored"))
    c = g1.core_config()
    assert keyframes in [len(s.backend.keyframes) for s in load_maps(lost, c.color, c.backend)[1]] and len(frames(lost)) == 2


def until(m, done, seconds=20.0):
    end, m._next_background = time.monotonic() + seconds, np.inf
    while not done():
        assert time.monotonic() < end
        m.step()
        time.sleep(0.002)


def test_saving_takes_its_turn_and_the_map_goes_on_meanwhile(run, mapping, tmp_path, monkeypatch):
    savez, writing, most = np.savez_compressed, [], []

    def slow(file, **arrays):
        writing.append(1), most.append(len(writing)), time.sleep(0.1)
        savez(file, **arrays)
        writing.pop()
    monkeypatch.setattr(np, "savez_compressed", slow)
    m = mapping(autosave=str(tmp_path / "live"), autosave_period=0.0)
    quick(run[1][:20], m.map)
    m.step()                                                                # an autosave has begun
    start = time.monotonic()
    m._request({"do": "save", "path": str(tmp_path / "live")})
    m._request({"do": "save", "path": "/proc/nowhere"})
    assert time.monotonic() - start < 0.5 and not m.answers                 # writing it all takes 1.2 s
    m.autosave = None
    until(m, lambda: len(m.answers) == 2)
    assert [a["ok"] for a in m.answers] == [True, False] and max(most) == 1 and len(frames(tmp_path / "live")) == 1


def test_an_autosave_waits_for_the_first_scan(run, lost, mapping):
    """A process without a sensor would replace a map by nothing."""
    m, before = mapping(autosave=str(lost), autosave_period=0.0), (lost / INDEX).read_text()
    m.step(), m._write_all()
    assert (lost / INDEX).read_text() == before
    quick(run[1][:3], m.map)
    m.step(), m._write_all()
    assert (lost / INDEX).read_text() != before


def test_the_autosave_of_an_earlier_run_is_kept_once_more(lost, office, tmp_path):
    """After an empty battery the program is started again as usual, and has an autosave one minute later."""
    content = (lost / INDEX).read_text()
    kept = map_files.keep_earlier(lost)
    assert (kept / INDEX).read_text() == content and not lost.exists() and len(frames(kept)) == 2
    assert map_files.keep_earlier(lost) is None                             # nothing there
    shutil.copytree(office, lost)
    assert map_files.keep_earlier(lost) == kept and len(frames(kept)) == 1
    shutil.copytree(office, lost)
    (kept / INDEX).unlink()                                                 # not one of these directories
    other = map_files.keep_earlier(lost)
    assert other != kept and kept.exists() and len(frames(other)) == 1


def test_a_process_that_dies_by_an_error_leaves_its_task(run, monkeypatch):
    prefix, steps = f"stored{time.monotonic_ns()}_", []

    def step(self):
        if not steps:
            quick(run[1][:20], self.map)
            self.map.planner.go_to([6.0, 0.5])
            self.guidance.write(self.map.guidance(time.monotonic()).buffer())
            steps.append(self.map.frame)
            return True
        raise RuntimeError("an error nobody has thought of")
    monkeypatch.setattr(Mapping, "step", step)
    monkeypatch.setattr(app, "_stop_event", threading.Event)
    with pytest.raises(RuntimeError):
        app.main(["mapping", "--prefix", prefix])
    left = Mapping._left_behind(prefix)
    assert left is not None and left.goal.position[0] == 6.0 and left.frame == steps[0]
    m = Mapping(g1.core_config(), prefix=prefix)                            # takes the channel over and removes it in the end
    m.close()
    assert Mapping._left_behind(prefix) is None


def test_what_another_version_has_left_is_ignored(mapping):
    prefix = f"stored{time.monotonic_ns()}_"
    slot = contract.slot(contract.GUIDANCE, True, prefix=prefix)
    slot.write(pack({"t": 1.0, "goal": None, "exhausted": False, "session": 0.0, "localised": True, "map_t": 0.0, "goal_sigma": 0.0}, {"T": np.eye(4)}))
    assert mapping(prefix)._left is None
    slot._shm.close()


def test_a_new_process_goes_on_from_the_autosave_unless_that_kills_it(tmp_path):
    live = tmp_path / "live"
    live.mkdir()
    args = ["mapping", "--map", "office"]
    revive = app.Revival(args, str(live))
    assert revive(100.0) == args                                            # nothing has been stored yet
    (live / INDEX).write_text("{}")
    assert app.Revival(args, str(live))(100.0) == args                      # that was there before this run
    resumed = args + ["--resume", str(live)]
    assert [revive(t) for t in (3.0, 3.0, 100.0, 3.0)] == [resumed] * 4     # an accident may happen twice, if not one after the other
    assert revive(3.0) == args and not live.exists()                        # it has died at once two times: the map may be the reason
    assert [(d / INDEX).read_text() for d in tmp_path.iterdir()] == ["{}"]  # but keep it for a look at the reason
    assert app.Revival(args, None)(3.0) == args


def test_a_new_mapping_process_keeps_the_calibration_that_was_adopted(tmp_path):
    """The monitor has replaced it in the process that died and has left a file beside the original one, the second time beside that."""
    front, low = tmp_path / "front.toml", tmp_path / "front_low.toml"
    older, first, second, other, broken = (tmp_path / f"front{x}.toml" for x in ("_20261224_080000", "_20261224_090000", "_20261224_090000_20261224_091500_1", "_new", "_20261224_100000"))
    now = time.time()

    def write(path, age):
        save_camera(path, named_camera("forward"), {"driver": "v4l2"})
        os.utime(path, (now - age, now - age))
    for path, age in ((front, 900), (low, 900), (older, 900), (other, -4)):
        write(path, age)
    args = ["app", "mapping", "--camera", str(front), "--camera", str(low), "--camera", "forward", "--map", str(front)]
    revive = app.Revival(args, None)
    assert revive(50.0) == args
    broken.touch()                                                           # the process has died in this moment
    os.utime(broken, (now + 4, now + 4))
    for path, age in ((first, -1), (second, -2)):
        write(path, age)
        assert revive(50.0) == [*args[:3], str(path), *args[4:]]


def test_a_child_that_has_worked_for_long_is_restarted_at_once():
    c = app.Child("x", ["-c"], python="/bin/true")
    c.start()
    c.process.wait()
    assert "ended" in c.check(c.began + 5.0) and c._delay == 1.0
    c.check(c._due), c.process.wait()
    assert "ended" in c.check(c.began + 500.0) and c._due == pytest.approx(c.began + 500.5)


def test_all_processes_are_told_to_end_at_once(tmp_path):
    """Writing a large map takes a while. Control must not go on commanding the robot meanwhile."""
    code = """import runpy, signal, sys, time
def end(*_):
    open(sys.argv[1], 'w').write(repr(time.monotonic())), time.sleep(float(sys.argv[2])), sys.exit(0)
signal.signal(signal.SIGTERM, end)
open(sys.argv[1] + '.ready', 'w').close()
time.sleep(30)
"""
    (tmp_path / "waits.py").write_text(code)
    children = []
    for name, pause in (("control", "0"), ("mapping", "1.5")):
        c = app.Child(name, [])
        c.process = subprocess.Popen([sys.executable, "-I", str(tmp_path / "waits.py"), str(tmp_path / name), pause])
        children.append(c)
    end = time.monotonic() + 10
    while not all((tmp_path / f"{c.name}.ready").exists() for c in children) and time.monotonic() < end:
        time.sleep(0.01)
    codes = [c.process for c in children]
    app.end_all(children, {"mapping": 10.0})
    assert [p.returncode for p in codes] == [0, 0]
    a, b = (float((tmp_path / c.name).read_text()) for c in children)
    assert abs(a - b) < 0.5
