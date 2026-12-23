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
from realtime.navigation.navigator import GlobalPlanner, NavigatorConfig
from realtime.navigation.reanchor import StampedPath, reanchor
from realtime.runtime import contract
from realtime.runtime.channels import SharedLatest, SharedRing
from realtime.runtime.front import FrontEnd
from realtime.runtime.links import Inbox, Link, ask
from realtime.runtime.map_server import MapServer
from realtime.runtime.messages import Goal, Guidance, PoseHistory, Report, ScanPacket, pack, unpack
from realtime.runtime.recorder import Player, Recorder, info, read
from realtime.simulation.synthetic import walk
from realtime.simulation.world import World

PREFIX = f"test{os.getpid()}_"


@pytest.fixture(scope="module")
def run():
    """A walk of 16 s through a room with some furniture, as packets of the control half."""
    w = World(name="room")
    w.floor(-4, -3, 14, 4).wall(-4, -3, 14, -3).wall(-4, 4, 14, 4).wall(-4, -3, -4, 4).wall(14, -3, 14, 4)
    w.box(2, -2.2, 0, 3, -1.4, 1.1).box(6, 2.0, 0, 6.5, 3.2, 1.8).cylinder(9, -1.6, 0, 0.3, 1.5).box(11.5, 1.0, 0, 12.4, 1.8, 0.8)
    data = walk(w, 16.0, speed=0.7, seed=3)
    front, packets, k = FrontEnd(g1.core_config(), session=1.0), [], 0
    for scan in data.scans:
        j = np.searchsorted(data.imu[:, 0], scan.t_end + 0.012)
        front.on_imu(data.imu[k:j])
        k = j
        packet = front.on_scan(scan)[1]
        if packet is not None:
            packets.append(packet)
    truth = {round(s.t_end, 3): T for s, T in zip(data.scans, data.truth)}
    assert len(packets) > 90
    return data, packets, truth


def feed(server, packets, start=0.0):
    for k, p in enumerate(packets):
        server.on_packet(p)
        if k % 2 == 0:
            server.background(start + p.t)
    return server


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


def test_commands_follow_the_pelvis_when_the_waist_turns(run):
    f, s = FrontEnd(g1.core_config(), session=8.0), run[1][-1]
    ahead = f.T_imu_body.copy()
    f.on_waist(g1.body_imu(0.4))                                                 # the torso, and the LiDAR with it, looks to the left
    d = inv(s.T_odom_imu @ ahead) @ (s.T_odom_imu @ f.T_imu_body)
    assert yaw_of(d) == pytest.approx(-0.4, abs=1e-6)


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
    assert reanchor(StampedPath(10.0, path, np.eye(4)), 10.5, np.zeros(3), 0, far).reason == "invalid"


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


def test_map_is_the_same_through_a_buffer(run):
    direct, coded = MapServer(g1.core_config()), MapServer(g1.core_config())
    feed(direct, run[1][:60])
    feed(coded, [ScanPacket.read(p.buffer()) for p in run[1][:60]])
    a, b = direct.color.extract(), coded.color.extract()
    np.testing.assert_array_equal(a["xyz"], b["xyz"])
    np.testing.assert_array_equal(direct.grid.state, coded.grid.state)


def test_stored_map_is_continued_by_another_session(run, tmp_path):
    data, packets, truth = run
    first = feed(MapServer(g1.core_config()), packets)
    first.save(tmp_path / "map")
    second = MapServer.load(g1.core_config(), tmp_path / "map")
    assert not second.backend.localised and second.guidance(0.0).goal is None
    np.testing.assert_array_equal(first.grid.state, second.grid.state)
    assert len(first.color.extract()["xyz"]) == len(second.color.extract()["xyz"])
    # The same place again, but the odometry starts somewhere else and looks another way.
    D = make(rot("z", 1.1), [3.0, -7.0, 0.4])
    later = []
    for p in packets[45:]:
        track = p.trajectory.copy()
        track[:, 0] += 100
        later.append(ScanPacket(**{**p.__dict__, "t": p.t + 100, "session": 2.0, "T_odom_imu": D @ p.T_odom_imu, "trajectory": track}))
    before, found = len(second.color.extract()["xyz"]), None
    for k, p in enumerate(later):
        second.on_packet(p)
        second.background(200.0 + k)
        if found is None and not second.backend.localised:
            assert len(second.color.extract()["xyz"]) == before          # nothing is written while the robot is lost
        elif found is None:
            found = k
    # The room looks almost the same after half a turn (90 % of the points agree), so it must not answer at once.
    assert found is not None and found < 45
    E = inv(second.backend.T_map_odom @ D)
    assert np.linalg.norm(transform(E, later[found].T_odom_imu[None, :3, 3])[0] - later[found].T_odom_imu[:3, 3]) < 0.1 and rotation_angle(E[:3, :3]) < 0.02
    ids = {e[0] for e in second.backend.edges} | {e[1] for e in second.backend.edges}
    n = len(second.backend.keyframes)
    if n > len(first.backend.keyframes):
        assert ids == set(range(n)) and any(e[0] < len(first.backend.keyframes) <= e[1] for e in second.backend.edges)      # one connected graph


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
                assert not server.backend.localised and len(server.color) == voxels > 1000      # the map is kept, but nothing is added
            sessions.append(packet.session)
    assert len(set(sessions)) == 2 and sessions[-1] == pytest.approx(8.5, abs=0.5) and waiting > 5
    assert front.lat.events("odometry_restarted") == 1


def test_mixed_files_are_refused(run, tmp_path):
    m = feed(MapServer(g1.core_config()), run[1][:30])
    m.save(tmp_path / "a")
    m.save(tmp_path / "b")
    (tmp_path / "a" / "grid.npz").replace(tmp_path / "b" / "grid.npz")
    with pytest.raises(ValueError):
        MapServer.load(g1.core_config(), tmp_path / "b")


def test_restarted_mapping_process_takes_over(run):
    packets = run[1]
    m = feed(MapServer(g1.core_config()), packets[:50])
    goal = m.planner.go_to((6.0, 0.5))
    m.background(1e3)
    left = Guidance.read(m.guidance(1e3).buffer())
    n = MapServer(g1.core_config())
    n.resume(left, packets[50])
    assert n.backend.localised and n.planner.goal.id == goal.id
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
