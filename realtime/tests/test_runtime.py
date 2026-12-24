"""Channels, messages, the split between control and mapping, stored maps, recording. Synthetic data only."""
import os
import threading
import time
from types import SimpleNamespace

import numpy as np
import pytest

from realtime.config import g1
from realtime.geometry import inv, make, rot, rotation_angle, transform, yaw_of
from realtime.mapping.backend import BackendConfig, Keyframe, MapBackend
from realtime.mapping.consistency import ConsistencyCheck
from realtime.navigation.navigator import GlobalPlanner, NavigatorConfig
from realtime.navigation.reanchor import StampedPath, reanchor
from realtime.runtime import contract
from realtime.runtime.channels import SharedLatest, SharedRing
from realtime.runtime.front import FrontEnd
from realtime.runtime.links import Inbox, Link, ask
from realtime.runtime.map_server import MapServer
from realtime.runtime.messages import Goal, Guidance, PoseHistory, Report, ScanPacket, pack, unpack
from realtime.runtime.processes import Control
from realtime.runtime.recorder import Player, Recorder, info, read
from realtime.runtime.stored import StoredMap
from realtime.simulation.synthetic import walk
from realtime.simulation.world import World

from .conftest import feed

PREFIX = f"test{os.getpid()}_"


# ---- channels ---------------------------------------------------------------------------------------
def test_slot_reader_needs_no_capacity():
    a = SharedLatest(PREFIX + "s", 5000, True)
    b = SharedLatest(PREFIX + "s")
    a.write(np.arange(1000, dtype=np.float32), t=1.5)
    head, x = b.read()
    assert head["t"] == 1.5 and np.array_equal(x, np.arange(1000)) and b.read() is None
    b.close(), a.close()


def test_link_finds_a_restarted_writer():
    link = Link("x", prefix=PREFIX, check=0.0)
    assert link.read() is None and np.isinf(link.age())
    for k in range(3):
        w = contract.slot("x", True, prefix=PREFIX)
        w.write(np.array([k]), k=k)
        assert link.read()[0]["k"] == k
        w.close()
    assert link.attached == 3
    link.close()


def test_ring_reports_what_it_lost():
    w, r = SharedRing(PREFIX + "r", 4, 64, True), None
    r = SharedRing(PREFIX + "r")
    for k in range(10):
        w.write(np.array([k], float), float(k))
    got = []
    while (m := r.read()) is not None:
        got.append(int(m[1][0]))
    assert got == sorted(got) and got[-1] == 9 and len(got) + r.lost == 10
    r.close(), w.close()


def test_inbox_answers_and_times_out():
    box = Inbox("who", PREFIX)
    stop = threading.Event()

    def serve():
        while not stop.wait(0.002):
            for m in box.poll():
                box.reply(m, {"ok": True, "echo": m["x"]})

    t = threading.Thread(target=serve)
    t.start()
    assert ask("who", {"x": 5}, 2.0, PREFIX) == {"ok": True, "echo": 5}
    stop.set(), t.join()
    with pytest.raises((TimeoutError, OSError)):
        ask("who", {"x": 5}, 0.1, PREFIX)
    box.close()
    with pytest.raises(OSError):
        ask("who", {"x": 5}, 0.1, PREFIX)


# ---- messages ---------------------------------------------------------------------------------------
def test_pack_keeps_types_and_empty_arrays():
    arrays = {"a": np.arange(7, dtype=np.int16), "b": np.zeros((0, 3), np.float32), "c": np.random.default_rng(0).normal(size=(3, 5)), "d": np.array([True, False])}
    meta, out = unpack(pack({"x": 1, "s": "中文"}, arrays))
    assert meta == {"x": 1, "s": "中文"}
    for k, v in arrays.items():
        assert out[k].dtype == v.dtype and out[k].shape == v.shape and np.array_equal(out[k], v)


def test_messages_survive_the_buffer(run):
    p = run[1][50]
    q = ScanPacket.read(p.buffer())
    for k in ("t", "session", "index", "sigma", "trusted", "ground_offset"):
        assert getattr(p, k) == getattr(q, k)
    for k in ("T_odom_imu", "trajectory", "points", "moving", "cleared"):
        np.testing.assert_array_equal(getattr(p, k), getattr(q, k))
    np.testing.assert_array_equal(p.local.state, q.local.state)
    g = Guidance(3.0, np.eye(4), Goal(4, np.array([1.0, 2.0]), 0.5, "门"), np.random.default_rng(0).normal(size=(9, 2)), False, 1.0, True, 2.9)
    h = Guidance.read(g.buffer())
    assert h.goal.id == 4 and h.goal.label == "门" and np.array_equal(h.goal.position, g.goal.position) and np.array_equal(h.path, g.path)
    r = Report.read(Report(1.0, 4, "goto", 2, 1, [0.1, 0, 0.2], 0.1, "x", "active", ["a"], np.zeros((3, 3))).buffer())
    assert r.mode == "goto" and r.command == [0.1, 0, 0.2] and r.local_path.shape == (3, 3)


def test_mapping_process_knows_the_same_poses(run):
    data, packets, truth = run
    h = PoseHistory()
    for p in packets:
        h.add(p.trajectory)
    p = packets[-1]
    A = p.T_odom_imu @ inv(truth[round(p.t, 3)])
    for q in packets[-12:-1]:
        T = h.state_at(q.t)[0]
        assert np.linalg.norm((inv(A @ truth[round(q.t, 3)]) @ T)[:3, 3]) < 0.03
    assert h.state_at(p.t + 0.01) is None and h.state_at(p.t - 60) is None      # never extrapolated
    h.add(packets[0].trajectory)                                                 # another session
    assert h.state_at(p.t) is None


def test_control_reports_and_filters_guidance_of_another_session(run):
    f = FrontEnd(g1.core_config(), session=7.0)
    assert f.report(1.0).goal_id == 0
    f.guidance = Guidance(1.0, np.eye(4), Goal(1, np.array([1.0, 0.0])), None, False, 6.0)
    f.plan(1.0)
    assert f.nav.goal is None


def test_the_operator_learns_what_the_depth_camera_is_worth():
    f = FrontEnd(g1.core_config(), session=9.0)
    assert Report.read(f.report(1.0).buffer()).near is None                      # there is no such camera
    f.on_depth(0.5, np.zeros((10, 3), np.float32), np.zeros(3))
    f.near.state = "misaligned"
    r = Report.read(f.report(1.0).buffer())
    assert r.near["state"] == "misaligned" and r.near["tilt_deg"] == 0.0


def test_commands_follow_the_pelvis_when_the_waist_turns(run):
    f, s = FrontEnd(g1.core_config(), session=8.0), run[1][-1]
    ahead = f.T_imu_body.copy()
    f.on_waist(g1.body_imu(0.4))                                                 # the torso, and the LiDAR with it, looks to the left
    d = inv(s.T_odom_imu @ ahead) @ (s.T_odom_imu @ f.T_imu_body)
    assert yaw_of(d) == pytest.approx(-0.4, abs=1e-6)


def test_depth_points_reach_the_front_end_of_the_control_process():
    prefix = f"{PREFIX}d_"
    points, lens = np.random.default_rng(0).normal(size=(3000, 3)).astype(np.float32), [0.06, 0.01, 0.42]
    c = Control(g1.core_config(), prefix=prefix).start()
    slot = contract.slot(contract.NEAR, True, prefix=prefix)
    try:
        assert ask("control", {"do": "status"}, prefix=prefix)["near_field"]["state"] == "silent"
        end = time.monotonic() + 3
        while not c.front.near._pictures and time.monotonic() < end:
            slot.write(points, t=time.monotonic() - 0.03, lens=lens, arrival=time.monotonic(), camera="head")
            time.sleep(0.05)
        t, got, place = c.front.near._pictures[-1]
    finally:
        slot.close(), c.close()
    np.testing.assert_array_equal(got, points)
    np.testing.assert_allclose(place, lens)
    assert 0 < time.monotonic() - t < 2


def test_a_locked_waist_only_turns():
    q = np.zeros(29)
    q[12:15] = 0.3, 0.2, -0.1
    assert g1.waist_angles(q, 5) == pytest.approx((0.3, 0.2, -0.1))
    for other in (6, 4, None):                                                    # roll and pitch are readings of motors that do not exist
        assert g1.waist_angles(q, other) == pytest.approx((0.3, 0.0, 0.0))


def test_useless_predictions_are_refused():
    far = lambda p: np.full(len(p), 9.0)
    path = np.column_stack([np.linspace(0.2, 2.0, 10), np.zeros(10)])
    good = StampedPath(10.0, path, np.eye(4))
    assert reanchor(good, 10.5, np.zeros(3), 0, far).reason == "ok"
    assert reanchor(good, 9.0, np.zeros(3), 0, far).reason == "invalid"          # taken in the future: wrong clock
    assert reanchor(good, 10.5, np.full(3, np.nan), 0, far).reason == "invalid"
    path = path.copy()
    path[4, 1] = np.nan
    for bad in (path, path[:0], np.array([[1.0, 0.0], [1e200, 0.0]])):
        assert reanchor(StampedPath(10.0, bad, np.eye(4)), 10.5, np.zeros(3), 0, far).reason == "invalid"
    for doubt in (np.nan, np.inf):
        assert reanchor(StampedPath(10.0, good.points_body, np.eye(4), confidence=doubt), 10.5, np.zeros(3), 0, far).reason == "invalid"


def test_a_prediction_may_lead_out_of_a_tight_place():
    """The robot stands closer to something than a path usually has to keep away."""
    path = StampedPath(9.5, np.column_stack([np.linspace(0.1, 1.5, 15), np.zeros(15)]), np.eye(4), goal_id=1)

    def ask(*clearance):
        return reanchor(path, 10.0, np.zeros(2), 1, lambda p: np.interp(p[:, 0], *clearance))
    assert len(ask([0.0, 0.5, 2.0], [0.24, 0.30, 0.60]).path) > 12
    assert ask([0.0, 0.3, 2.0], [0.24, 0.15, 0.60]).reason == "blocked"      # it gets tighter first
    assert ask([0.0, 0.3, 0.4, 2.0], [0.0, 0.0, 0.6, 0.6]).reason == "blocked"       # a cell under the robot is taken for a wall
    r = ask([0.0, 2.0], [0.24, 0.24])
    assert r.path is None or np.linalg.norm(r.path[-1]) < 0.55               # it has to be over soon


# ---- mapping half -----------------------------------------------------------------------------------
def test_images_are_fused_with_the_calibrated_clock(run, monkeypatch):
    m, seen = feed(MapServer(g1.core_config()), run[1][:20]), []
    monkeypatch.setattr("realtime.runtime.map_server.camera_motion", lambda poses, cam, t: seen.append(t))
    cam = g1.forward_camera(64, 48)
    cam.time_offset = 0.05
    image, t = np.zeros((48, 64, 3), np.uint8), run[1][19].t
    m.offer_image(0, cam, image, t - 0.04)                                       # exposed after the end of the newest scan
    assert not seen
    m.on_packet(run[1][20])
    assert seen == [pytest.approx(t + 0.01)]


@pytest.mark.parametrize("rate", [15.0, 30.0])
@pytest.mark.parametrize("lag", [0.05, 0.3, 1.5])
def test_late_scans_do_not_starve_the_pictures(run, monkeypatch, lag, rate):
    """A picture waits for the scan that covers it. When scans come later than the next picture, one picture has to be kept."""
    m, used = MapServer(g1.core_config()), []
    monkeypatch.setattr(m, "on_image", lambda k, cam, image, t, **kw: used.append(t) or m._last_color.__setitem__(k, t))
    packets, cam, image = run[1][:80], g1.forward_camera(64, 48), np.zeros((48, 64, 3), np.uint8)
    events = [(p.t + lag, 0, p) for p in packets] + [(t + 0.04, 1, t) for t in np.arange(packets[0].t, packets[-1].t, 1 / rate)]
    for _, kind, x in sorted(events, key=lambda e: e[:2]):
        m.on_packet(x) if kind == 0 else m.offer_image(0, cam, image, float(x))
    rate_used = len(used) / (packets[-1].t - packets[0].t)
    assert 2.0 < rate_used < 2.6 and (np.diff(used) >= m.cfg.color_period - 1e-6).all()


def test_a_camera_clock_that_is_set_back_does_not_block_the_pictures(run, monkeypatch):
    m, used = feed(MapServer(g1.core_config()), run[1][:20]), []
    monkeypatch.setattr(m, "on_image", lambda k, cam, image, t, **kw: used.append(t))
    cam, image, t = g1.forward_camera(64, 48), np.zeros((48, 64, 3), np.uint8), run[1][19].t
    m.offer_image(0, cam, image, t + 1e6)                                        # a wrong stamp
    m.offer_image(0, cam, image, t - 0.01)
    assert used == [t - 0.01]


def test_map_is_the_same_through_a_buffer(run):
    direct, coded = MapServer(g1.core_config()), MapServer(g1.core_config())
    feed(direct, run[1][:60])
    feed(coded, [ScanPacket.read(p.buffer()) for p in run[1][:60]])
    a, b = direct.color.extract(), coded.color.extract()
    np.testing.assert_array_equal(a["xyz"], b["xyz"])
    np.testing.assert_array_equal(direct.grid.state, coded.grid.state)


def known_cells(grid):
    """Rows (x, y, state) of all known cells, independent of how far the array reaches."""
    y, x = np.nonzero(grid.state)
    o = np.round(grid.origin / grid.cell).astype(int)
    return np.column_stack([x + o[0], y + o[1], grid.state[y, x]])


def test_stored_map_is_continued_by_another_session(run, tmp_path):
    data, packets, truth = run
    first = feed(MapServer(g1.core_config()), packets)
    first.save(tmp_path / "map")
    first._add_patch(first.backend.close_keyframe(packets[-1].t))            # as it has been stored
    second = MapServer.load(g1.core_config(), tmp_path / "map")
    stored = second.stored[0]
    assert not second.joined and not second.guidance(0.0).localised and len(second.color) == 0
    np.testing.assert_array_equal(first.grid.state, stored.grid.state)
    assert len(first.color.extract()["xyz"]) == len(stored.color)
    # The same place again, but the odometry starts somewhere else and looks another way.
    D = make(rot("z", 1.1), [3.0, -7.0, 0.4])
    later = []
    for p in packets[45:]:
        track = p.trajectory.copy()
        track[:, 0] += 100
        later.append(ScanPacket(**{**p.__dict__, "t": p.t + 100, "session": 2.0, "T_odom_imu": D @ p.T_odom_imu, "trajectory": track}))
    before, found, goal = len(stored.color), None, None
    for k, p in enumerate(later):
        second.on_packet(p)
        if k == 1:                                                           # a task is possible before the robot knows where it is
            goal = second.planner.go_to(transform(D, np.array([[2.0, 0.5, 0.0]]))[0, :2], 0.3)
        second.background(200.0 + k)
        if found is None and not second.joined:
            assert len(stored.color) == before and len(second.color) > 0     # the stored map is not touched meanwhile
        elif found is None:
            found = k
            assert second.planner.goal.id == goal.id and second.planner.goal.yaw == pytest.approx(0.3 - 1.1, abs=0.03)
            np.testing.assert_allclose(second.planner.goal.position, [2.0, 0.5], atol=0.1)      # the same place in the other frame
            assert before < len(second.color) < 1.3 * before
            assert (second.grid.state > 0).sum() > 0.95 * (first.grid.state > 0).sum()
    # The room looks almost the same after half a turn (90 % of the points agree), so it must not answer at once.
    assert found is not None and found < 45
    E = inv(second.backend.T_map_odom @ D)
    assert np.linalg.norm(transform(E, later[found].T_odom_imu[None, :3, 3])[0] - later[found].T_odom_imu[:3, 3]) < 0.1 and rotation_angle(E[:3, :3]) < 0.02
    ids = {e[0] for e in second.backend.edges} | {e[1] for e in second.backend.edges}
    frames = second.backend.keyframes
    assert ids == set(range(len(frames))) == {k.id for k in frames}
    assert any(frames[e[0]].session != frames[e[1]].session for e in second.backend.edges)        # one connected graph
    # The union can be stored and is found again as a whole.
    second.save(tmp_path / "both")
    second._add_patch(second.backend.close_keyframe(later[-1].t))
    third = MapServer.load(g1.core_config(), tmp_path / "both").stored[0]
    np.testing.assert_array_equal(known_cells(second.grid), known_cells(third.grid))
    assert len(third.color) == len(second.color) and third.backend._fixed == second.backend._fixed > 0


def test_a_wrong_place_contradicts_the_map(run):
    """Half a turn away the scan still fits, but it shows walls where the map knows free ground, and the reverse."""
    m = feed(MapServer(g1.core_config()), run[1])
    check, k = ConsistencyCheck(m.grid, m.color), m.backend.keyframes[-1]
    cloud, ground = k.points(), float(k.T_map_imu[2, 3] + run[1][-1].ground_offset)
    right = check(k.T_map_imu, cloud, ground)
    assert right.ok and right.conflict < 0.02 * right.common and right.common > 5
    for turn, shift in ((np.pi, 0.0), (0.0, 1.5), (np.pi / 2, 0.0)):
        T = make(rot("z", turn), [shift, 0, 0]) @ k.T_map_imu
        assert not check(T, cloud, ground).ok


def test_a_place_explains_what_is_measured_just_behind_its_walls(run):
    """Points of a wall scatter around its surface, and nobody has ever seen the cells behind it. If they counted as unexplained, the
    walls of the right place would hardly speak against another one."""
    m = feed(MapServer(g1.core_config()), run[1])
    check, k = ConsistencyCheck(m.grid, m.color), m.backend.keyframes[-1]
    cloud, ground = k.points(), float(k.T_map_imu[2, 3] + run[1][-1].ground_offset)
    away = cloud[:, :2] / np.linalg.norm(cloud[:, :2], axis=1, keepdims=True)
    cloud = np.column_stack([cloud[:, :2] + np.random.default_rng(0).normal(0, 0.03, (len(cloud), 1)) * away, cloud[:, 2]]).astype(np.float32)
    right, turned = check(k.T_map_imu, cloud, ground), check(make(rot("z", np.pi / 2) @ k.T_map_imu[:3, :3], k.T_map_imu[:3, 3]), cloud, ground)
    new = turned.points < 0
    assert right.ok and new.sum() > 300 and (right.points[new] > 0).mean() > 0.75       # the rest is farther away than the map reaches


def test_people_who_walk_are_not_part_of_the_place(run):
    """The cloud by which the robot is recognised and loops are closed. With the trail of a passer-by the right place contradicts the map."""
    p, m = run[1][40], MapServer(g1.core_config())
    someone = np.random.default_rng(0).uniform([-0.9, -0.2, -0.2], [-0.5, 0.2, 0.2], (400, 3)).astype(np.float32)
    m.on_packet(ScanPacket(**{**p.__dict__, "points": np.concatenate([p.points, someone]), "moving": np.arange(len(p.points), len(p.points) + 400, dtype=np.int32)}))
    cloud = m.backend.recent_cloud()[0]
    assert len(cloud) > 1000 and not (np.abs(cloud - [-0.7, 0, 0]) < [0.25, 0.25, 0.25]).all(1).any()


def test_people_next_to_the_robot_do_not_make_the_wrong_place_certain():
    """The hall looks the same after half a turn. Two people contradict the map at the right place only, because at the other one they
    stand where nothing has been seen yet. That does not make it the only possible one."""
    w = World(name="hall")
    w.floor(-2, -5, 12, 5).wall(-2, -5, 12, -5).wall(-2, 5, 12, 5).wall(-2, -5, -2, 5).wall(12, -5, 12, 5)
    for x, y in ((3.0, 3.2), (3.0, -3.2), (7.0, 3.2), (7.0, -3.2)):
        w.cylinder(x, y, 0, 0.25, 2.7)
    data, front, m, k = walk(w, 7.0, speed=0.7, seed=1, stand=2.0), FrontEnd(g1.core_config(), session=1.0), MapServer(g1.core_config()), 0
    for scan in data.scans:
        j = np.searchsorted(data.imu[:, 0], scan.t_end + 0.012)
        front.on_imu(data.imu[k:j])
        k, packet = j, front.on_scan(scan)[1]
        if packet is not None:
            m.on_packet(packet)
            m.background(packet.t)
    kf = m._add_patch(m.backend.close_keyframe(m.packet.t))
    a, z = (x.ravel() for x in np.meshgrid(np.linspace(-1.5, 1.5, 30), np.arange(0.05, 1.7, 0.1)))
    side = np.column_stack([0.22 * np.cos(a) - 0.9, 0.22 * np.sin(a), m.packet.ground_offset + z])
    people = [transform(inv(kf.T_map_imu), side @ rot("z", turn).T + kf.T_map_imu[:3, 3]) for turn in (0.0, 1.2)]
    s, T = StoredMap(m.color, m.backend, m.grid, m.things, m.no_go, "hall"), make(rot("z", 1.0), [3, 2, 0]) @ kf.T_odom_imu
    for t in (0.0, 1.0):
        assert s.look(t, np.concatenate([kf.points(), *people]).astype(np.float32), T) is None
    assert s.refused > 0


def test_joined_maps_keep_the_frame_of_the_stored_one():
    """Three keyframes of a stored map and two new ones, tied with an error. A loop closure must bend the new part."""
    pts = np.random.default_rng(0).uniform(-3, 3, (300, 3)).astype(np.float32)

    def walk(xs, y):
        b = MapBackend()
        for t, x in enumerate(xs):
            b.add_scan(float(t), make(None, [x, y, 0]), pts)
        return b
    old, new = walk(np.arange(0, 3.6, 0.6), 0.0), walk(np.arange(0, 2.5, 0.6), 0.0)
    n_old = len(old.keyframes)
    with pytest.raises(ValueError):
        new.join(old)                                                        # a keyframe is still open
    new.close_keyframe(9.0)
    new.move(make(rot("z", 0.2), [0.0, 1.0, 0.0]))
    m = len(new.keyframes)
    assert new.join(old) == m and [k.id for k in new.keyframes] == list(range(m + n_old))
    assert {k.session for k in new.keyframes[:m]}.isdisjoint(k.session for k in new.keyframes[m:])
    before = [k.T_map_imu.copy() for k in new.keyframes]
    seen = inv(before[m]) @ before[0]
    new.edges.append((m, 0, make(None, [0.0, 0.15, 0.0]) @ seen, 0.002, 0.05, True))
    new.optimize()
    np.testing.assert_allclose(new.keyframes[m].T_map_imu, before[m], atol=1e-9)
    assert np.linalg.norm(new.keyframes[0].T_map_imu[:3, 3] - before[0][:3, 3]) > 0.05
    np.testing.assert_allclose(new.T_map_odom @ new.keyframes[m - 1].T_odom_imu, new.keyframes[m - 1].T_map_imu, atol=1e-9)


def test_a_robot_that_was_blind_for_too_long_starts_a_new_odometry_frame(run):
    """The scans and IMU data of 2.5 s are missing. What the robot knew about its place is worth nothing afterwards."""
    data = run[0]
    front, server, k, a = FrontEnd(g1.core_config(), session=1.0), MapServer(g1.core_config()), 0, data.scans[0].t0 + 5.0
    sessions, waiting = [], 0
    for scan in data.scans:
        if a < scan.t_end < a + 2.5:
            continue
        j = np.searchsorted(data.imu[:, 0], scan.t_end + 0.012)
        rows, k = data.imu[k:j], j
        front.on_imu(rows[(rows[:, 0] < a) | (rows[:, 0] > a + 2.5)])
        packet = front.on_scan(scan)[1]
        front.guard(scan.t_end)
        if scan.t_end > a and packet is None:
            waiting += 1
            assert front.snapshot is None and "localisation" in front.last_safety.reasons
        if packet is not None:
            voxels = len(server.color)
            server.on_packet(packet)
            if sessions and packet.session != sessions[-1]:
                assert not server.joined and len(server.stored[0].color) == voxels > 1000       # the map is kept, but nothing is added
                assert len(server.color) < voxels and server.planner.goal is None
            sessions.append(packet.session)
    assert len(set(sessions)) == 2 and sessions[-1] == pytest.approx(8.5, abs=0.5) and waiting > 5
    assert front.lat.events("odometry_restarted") == 1


def test_the_planner_knows_whether_its_commands_move_the_robot(run):
    """They do not before somebody has armed it, and not in shadow mode, although the gate is open then."""
    data, front, k, free = run[0], FrontEnd(g1.core_config(), session=1.0), 0, []
    for i, scan in enumerate(data.scans[:25]):
        j = np.searchsorted(data.imu[:, 0], scan.t_end + 0.012)
        front.on_imu(data.imu[k:j])
        k = j
        front.on_scan(scan)
        if i == 20:
            assert front.safety.arm(scan.t_end)
        state = front.guard(scan.t_end, robot_state_age=0.0, executed=i != 23).state.value
        free.append((state, front.free))
    assert free[19:] == [("ready", False), ("active", True), ("active", True), ("active", True), ("active", False), ("active", True)]


@pytest.mark.parametrize("what,rates,state", [("a foot that hits the ground", [(0.0, 0.02, 3.8), (0.02, 0.04, -3.8)], "active"), ("a fall", [(0.0, 0.14, 3.0)], "latched")])
def test_a_hard_step_is_not_a_fall(run, what, rates, state):
    """The head of a real G1 that walks normally turns with up to 3.8 rad/s, but never for more than 20 ms (recordings of HR2-KILO)."""
    data, front, scans, tilt = run[0], FrontEnd(g1.core_config(), session=1.0), list(run[0].scans[:24]), 0.0
    imu, begin = data.imu[data.imu[:, 0] < scans[-1].t_end].copy(), scans[20].t_end + 0.1
    for a, b, w in rates:
        imu[(imu[:, 0] >= begin + a - 1e-4) & (imu[:, 0] < begin + b - 1e-4), 1] += w
    step = front.safety.step
    front.safety.step = lambda x: (seen.append(x.tilt), step(x))[1]
    seen = []
    for row in imu:
        front.on_imu(row[None])
        if scans and row[0] >= scans[0].t_end + 0.01:
            front.on_scan(scans.pop(0))
            if len(scans) == 4:
                assert front.safety.arm(row[0])
        out = front.guard(row[0], robot_state_age=0.0)
        if row[0] > begin + max(b for _, b, _ in rates):
            break
    assert out.state.value == state and max(seen) < front.cfg.safety.max_tilt, (what, out)


def test_restarted_mapping_process_takes_over(run):
    packets = run[1]
    m = feed(MapServer(g1.core_config()), packets[:50])
    goal = m.planner.go_to((6.0, 0.5))
    m.background(1e3)
    left = Guidance.read(m.guidance(1e3).buffer())
    n = MapServer(g1.core_config())
    n.resume(left, 1e3)
    assert n.joined and n.planner.goal.id == goal.id
    feed(n, packets[50:70], 1e3)
    np.testing.assert_allclose(n.backend.T_map_odom, left.T_map_odom, atol=1e-9)
    assert n.planner.path is not None and n.planner.go_to((0, 0)).id > goal.id


def test_goal_moves_with_the_map():
    g = GlobalPlanner(NavigatorConfig())
    g.go_to((5.0, 1.0), 0.3)
    g._visited = [np.array([0.0, 0.0])]
    left, right = make(None, [0.0, 0.0, 0.0]), make(rot("z", 0.1), [0.2, 0.0, 0.0])
    g.follow(lambda p: right if p[0] > 2 else left)
    np.testing.assert_allclose(g.goal.position, transform(right, np.array([[5.0, 1.0, 0.0]]))[0, :2])
    assert g.goal.yaw == pytest.approx(0.4) and not g._visited[0].any() and g.goal.id == 1


def test_goals_are_as_certain_as_the_way_to_them():
    b = MapBackend(BackendConfig(odom_drift=0.01, odom_sigma_pos=0.0, loop_sigma_pos=0.05))
    for k in range(21):                                                          # 20 m along a line, the last metre in the dark
        b.keyframes.append(Keyframe(k, float(k), make(None, [k, 0, 0]), make(None, [k, 0, 0]), np.zeros((0, 3), np.int16), float(k)))
        if k:
            b.edges.append((k - 1, k, make(None, [1.0, 0, 0]), 0.001, 0.4 if k == 20 else 0.0, False))
    s = b.relative_sigma()
    np.testing.assert_allclose(s[[20, 19, 0]], [0.0, np.hypot(0.4, 0.01), np.hypot(0.4, 0.2)], atol=1e-9)
    b.edges.append((2, 20, make(None, [18.0, 0, 0]), 0.001, 0.05, True))         # it has recognised an old place
    s = b.relative_sigma()
    assert s[2] == pytest.approx(0.05) and s[0] == pytest.approx(np.hypot(0.05, 0.02)) and s[19] < 0.2


@pytest.mark.parametrize("factor, fixed_end, problem", [(1.0, False, None), (1e-3, False, "point_times"), (1e-3, True, "point_times"), (1e-6, True, "point_times"),
                                                        (1e3, True, "point_times"), (1e3, False, "duration")])
def test_scans_with_point_times_in_other_units_are_refused(factor, fixed_end, problem):
    rel = (np.linspace(0, 0.1, 5000) * factor).astype(np.float32)
    scan = SimpleNamespace(t0=0.0, t_end=0.1 if fixed_end else float(rel[-1]), xyz=np.ones((5000, 3), np.float32), rel_time=rel)
    assert FrontEnd(g1.core_config()).scan_problem(scan) == problem


# ---- recording --------------------------------------------------------------------------------------
def test_recording_is_complete_and_survives_a_cut(tmp_path):
    imu, scan = contract.ring(contract.IMU, True, PREFIX), contract.ring(contract.SCAN, True, PREFIX)
    image = contract.slot(contract.IMAGE.format(0), True, 64 * 48 * 3, PREFIX)
    r = Recorder(tmp_path / "log", (contract.IMU, contract.SCAN, contract.IMAGE.format(0)), PREFIX)
    r.step()
    t0, stop = time.monotonic(), threading.Event()
    rng = np.random.default_rng(0)
    clouds = []
    for k in range(20):
        imu.write(np.column_stack([t0 + 0.005 * (np.arange(4) + 4 * k), rng.normal(size=(4, 6))]), t0)
        clouds.append(rng.normal(size=(50 + k, 3)).astype(np.float32))
        contract.write_scan(scan, clouds[-1], np.linspace(0, 0.09, 50 + k), t0 + k * 0.1, t0 + k * 0.1 + 0.1, t0)
        image.write(np.full((48, 64, 3), 10 * k, np.uint8), t=t0 + k * 0.1, camera="forward")
        r.step()
    r.close()
    got = list(read(tmp_path / "log"))
    assert sum(len(a) for _, n, _, a in got if n == contract.IMU) == 80
    np.testing.assert_array_equal(np.concatenate([a[:, :3] for _, n, _, a in got if n == contract.SCAN]), np.concatenate(clouds))
    pictures = [a for _, n, _, a in got if n == contract.IMAGE.format(0)]
    assert len(pictures) == 20 and abs(int(pictures[7].mean()) - 70) < 2
    s = info(tmp_path / "log")
    assert s["imu"]["sample_rate_hz"] == 200.0 and s["scan"]["scan_ms_p50"] == 100.0 and s["imu"]["stamps_go_back"] == 0
    f = next((tmp_path / "log").glob("*.g1log"))
    f.write_bytes(f.read_bytes()[:-1000])
    assert 0 < len(list(read(tmp_path / "log"))) < len(got)

    with pytest.raises(ValueError):
        Player(tmp_path / "log", contract.PREFIX)                    # never on the channels of the robot
    p, link, rows = Player(tmp_path / "log", PREFIX + "p_"), Link(contract.IMU, "ring", PREFIX + "p_", check=0.0), []
    t = threading.Thread(target=p.run, args=(stop,))
    t.start()
    playing = True
    while playing:
        playing = t.is_alive()                   # asked before the last look into the ring
        while (m := link.read()) is not None:
            rows.append(m[1])
        time.sleep(0.002)
    rows = np.concatenate(rows)
    assert len(rows) >= 60 and np.all(np.diff(rows[:, 0]) > 0) and abs(rows[-1, 0] - time.monotonic()) < 2       # stamps are in the present
    link.close(), p.close()
    for c in (imu, scan, image):
        c.close()


def test_depth_points_are_recorded_and_played(tmp_path):
    slot, r = contract.slot(contract.NEAR, True, prefix=PREFIX), Recorder(tmp_path / "log", prefix=PREFIX)
    rng, t0, sent, got = np.random.default_rng(1), time.monotonic(), [], []
    for k in range(12):
        sent.append(rng.normal(size=(500 + k, 3)).astype(np.float32))
        slot.write(sent[-1], t=t0 + 0.02 * k, lens=[0.1, 0.2, 0.3], arrival=t0 + 0.02 * k + 0.01, camera="head")
        r.step()
        time.sleep(0.02)
    r.close(), slot.close()
    assert info(tmp_path / "log")["near"]["messages"] == 12
    p, link = Player(tmp_path / "log", PREFIX + "q_"), Link(contract.NEAR, prefix=PREFIX + "q_", check=0.0)
    t = threading.Thread(target=p.run, args=(threading.Event(),))
    t.start()
    while t.is_alive():
        m = link.read()
        if m is not None:
            got.append(m)
        time.sleep(0.001)
    link.close(), p.close()
    assert len(got) >= 10 and all(np.array_equal(a, sent[len(a) - 500]) and h["lens"] == [0.1, 0.2, 0.3] for h, a in got)
    shift = [h["t"] - (t0 + 0.02 * (len(a) - 500)) for h, a in got]
    assert min(shift) > 0.5 and np.ptp(shift) < 1e-6 and got[-1][0]["arrival"] - got[-1][0]["t"] == pytest.approx(0.01)


def test_black_box_deletes_the_oldest(tmp_path):
    imu = contract.ring(contract.IMU, True, PREFIX)
    r = Recorder(tmp_path / "log", (contract.IMU,), PREFIX, segment_bytes=2000, keep=3)
    r.step()
    for k in range(100):
        imu.write(np.full((4, 7), k, float), 0.0)
        r.step()
    r.close(), imu.close()
    assert len(list((tmp_path / "log").glob("*.g1log"))) == 3
    values = [a[0, 0] for _, _, _, a in read(tmp_path / "log")]
    assert values == sorted(values) and values[-1] == 99 and values[0] > 50
