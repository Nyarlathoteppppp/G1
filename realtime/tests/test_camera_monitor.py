"""Background check of the cameras: with the real tracker in a synthetic room, then the plumbing with stand-ins. Simulation only."""
import json
import os
import threading
import time
from types import SimpleNamespace

import numpy as np
import pytest

from realtime.calibration.online import Health, OnlineStatus
from realtime.calibration.state import CameraCalibration, injection
from realtime.config import g1
from realtime.geometry import inv, matrix_to_quat, transform
from realtime.runtime import contract
from realtime.runtime.camera_monitor import CameraMonitor, MonitorConfig
from realtime.runtime.map_server import MapServer
from realtime.runtime.messages import PoseHistory, ScanPacket
from realtime.runtime.processes import Mapping
from realtime.sensors.camera_file import load_camera, save_camera

from .test_calibration import CAMERA, TRUE, Room, Trajectory

STOP, END = 25.0, 28.0            # the robot walks, then stands still
WRONG = TRUE.plus(-injection(1.0, 2.0, 15.0)).apply(CAMERA)


class Walk(Trajectory):
    def pose(self, t: float) -> np.ndarray:
        return super().pose(min(t, STOP))


def scan(walk: Trajectory, t: float, points: np.ndarray, moving=(), **kw) -> ScanPacket:
    """`points`: world. The odometry frame is the world."""
    rows = [(u, *walk.state_at(u)) for u in t - 0.1 + 0.02 * np.arange(1, 6)]
    rows = np.array([[u, *matrix_to_quat(T[:3, :3]), *T[:3, 3], *v, *w] for u, T, v, w, _ in rows])
    p = dict(t=t, session=1.0, index=0, T_odom_imu=walk.pose(t), trajectory=rows, points=transform(inv(walk.pose(t)), points).astype(np.float32),
             moving=np.array(moving, np.int32), cleared=np.zeros((0, 3), np.int32), sigma=0.01, trusted=True, ground_offset=-1.2, T_imu_body=np.eye(4), local=None)
    return ScanPacket(**p | kw)


def person(walk: Trajectory, t: float, rng: np.random.Generator, n: int = 400) -> np.ndarray:
    """Points 1.2 m in front of the camera, wherever it looks."""
    q = np.column_stack([rng.uniform(-0.6, 0.6, (n, 2)), np.full(n, 1.2)])
    return transform(walk.pose(t) @ TRUE.T_imu_cam, q)


@pytest.fixture(scope="module")
def recording():
    """10 scans and 2 images per second from a camera that sits and stamps as TRUE says."""
    room, walk, rng, out = Room(), Walk(), np.random.default_rng(1), []
    for k in range(1, int(END * 10) + 1):
        t = 0.1 * k
        if k % 5 == 2:
            image = room.render(CAMERA, walk.pose(t) @ TRUE.T_imu_cam) + rng.normal(0, 1.5, (CAMERA.height, CAMERA.width))
            out.append((t, None, np.clip(image, 0, 255).astype(np.uint8)))
        out.append((t, scan(walk, t, np.r_[person(walk, t, rng), room.cloud(rng, 1500)], range(400)), None))
    return out


def replay(recording, cam, config: MonitorConfig):
    """The monitor after the walk, what it has said and the models it wanted to be used."""
    poses, said, used, now = PoseHistory(30.0), [], [], [0.0]
    m = CameraMonitor(poses, config, say=lambda s: said.append((now[0], s)))
    for t, p, image in recording:
        now[0] = t
        if p is None:
            used.append((t, m.offer_image(0, cam, image, t - TRUE.time_offset)))
            continue
        poses.add(p.trajectory)
        m.on_scan(p)
        m.step()
    return m, said, used


def test_a_correct_calibration_raises_no_alarm_and_stays(recording):
    cam = TRUE.apply(CAMERA)
    m, said, used = replay(recording, cam, MonitorConfig(adopt=True))
    s = m.status()["0"]
    assert s["state"] == "converged" and not said and not s["warning"] and not s["adopted"] and s["problem"] is None
    assert s["deviation"]["deg"] < 0.15 and abs(s["deviation"]["ms"]) < 2 and all(u is cam for _, u in used)


def test_a_wrong_calibration_is_reported_and_adopted_when_the_robot_stands(recording):
    m, said, used = replay(recording, WRONG, MonitorConfig(adopt=True, adopt_after=5.0))
    (warned, text), (adopted, note) = said
    assert "differ" in text and warned < 22 and "changed" in note and STOP < adopted
    assert all((u is WRONG) == (t <= adopted) for t, u in used)
    new = CameraCalibration.of(used[-1][1])
    e, moved = new.minus(TRUE), new.T_imu_cam[:3, 3] - WRONG.T_imu_cam[:3, 3]
    assert np.degrees(np.linalg.norm(e[:3])) < 0.2 and abs(e[6]) < 0.002
    assert np.linalg.norm(moved) > 0.01 and abs(moved[2]) < 1e-3        # not the height


# ---- plumbing ---------------------------------------------------------------------------------------
ERROR = np.r_[0.01, -0.02, 0.01, 0.02, 0.03, -0.01, 0.01, 0]


class Stub:
    """Stands in for CameraTracker. It is sure that the calibration is off by `error`."""

    def __init__(self, cam, poses, up, error=ERROR, act=lambda t: None, settled=True, vague=1.0):
        self.start, self.up, self.error, self.act, self.settled, self.vague = CameraCalibration.of(cam), up, error, act, settled, vague
        self.changes, self.lost, self.stamps, self.clouds, self.cuts = [], False, [], [], []
        self.pairs = SimpleNamespace(drop_before=self.cuts.append)

    def offer(self, image, t, cloud):
        self.stamps.append(t), self.clouds.append(cloud), self.act(t)
        sigma, none = self.vague * np.r_[np.full(3, 0.002), np.full(3, 0.01), 0.002, 0], np.zeros((0, 8))
        return OnlineStatus(self.start.plus(self.error), sigma, none, none, Health.CONVERGED)


class Rig:
    """A monitor with stand-ins, fed like by the mapping loop."""

    def __init__(self, config=None, walk=None, files=None, **kw):
        self.stubs, self.said, self.used, self.poses, self.walk, self.kw = [], [], [], PoseHistory(30.0), walk or Walk(), kw

        def make(*a):
            self.stubs.append(Stub(*a, **self.kw))
            return self.stubs[-1]

        self.monitor = CameraMonitor(self.poses, config, files, tracker=make, say=self.said.append)
        self.image = np.zeros((CAMERA.height, CAMERA.width, 3), np.uint8)

    def feed(self, start: float, stop: float, step: bool = True, trusted: bool = True, sigma=lambda t: 0.01) -> None:
        wall, rng = np.column_stack([np.full(300, 3.0), np.random.default_rng(0).uniform([-2, 0], [2, 2.5], (300, 2))]), np.random.default_rng(1)
        for k in range(round(start * 10) + 1, round(stop * 10) + 1):
            p = scan(self.walk, 0.1 * k, np.r_[wall, person(self.walk, 0.1 * k, rng, 50)], range(300, 350), trusted=trusted, sigma=sigma(0.1 * k))
            self.poses.add(p.trajectory)
            self.monitor.on_scan(p)
            if k % 2 == 0:
                self.used.append(self.monitor.offer_image(0, CAMERA, self.image, p.t - 0.05))
            if step:
                self.monitor.step()


def test_the_mapping_loop_never_waits_and_the_memory_stays_bounded():
    entered, gate = threading.Event(), threading.Event()
    rig = Rig(act=lambda t: entered.set() or gate.wait(30))
    rig.monitor.start()
    rig.feed(0, 3, False)
    assert entered.wait(10)
    loop = threading.Thread(target=rig.feed, args=(3, 20, False), daemon=True)
    loop.start(), loop.join(20)
    assert not loop.is_alive() and not gate.is_set()                           # 17 s of data while the tracker hangs in its first call
    c = rig.monitor._cameras[0]
    assert len(rig.monitor._scans) < 25 and len(c.waiting) <= 3 and c.replaced > 25 and len(rig.stubs[0].stamps) == 1
    for t in np.arange(20, 50, 0.5):                                           # the LiDAR has stopped, the camera has not
        rig.monitor.offer_image(0, CAMERA, rig.image, t)
    assert len(c.waiting) <= 4
    more = threading.Event()
    rig.stubs[0].act = lambda t: more.set()
    gate.set()
    assert more.wait(10) and rig.stubs[0].stamps[1] > 18.4                     # it goes on with the newest image
    rig.monitor.close()
    assert not rig.monitor.thread.is_alive()


def test_only_static_points_in_view_are_used_and_nothing_across_a_gap():
    rig = Rig()
    rig.feed(0, 6)
    stub = rig.stubs[0]
    assert len(rig.stubs) == 1 and np.allclose(stub.up, [0, 0, 1], atol=0.05) and len(stub.stamps) == 9 and not stub.cuts
    assert all(len(q) > 50 and np.allclose(q[:, 0], 3.0, atol=0.02) for q in stub.clouds)       # the wall, not the person
    rig.feed(6, 6.3, trusted=False)
    rig.feed(6.3, 7)
    assert rig.monitor._scans[0].t > 6.3
    rig.feed(7, 12)
    assert len(rig.stubs) == 1 and stub.cuts == [np.inf] and not any(5.0 < t < 6.3 for t in stub.stamps)


def test_images_are_not_compared_while_the_odometry_drifts():
    """In a blank corridor the LiDAR does not see the motion along it. Long before the pose is no longer trusted, its error spoils the
    comparison of two images; where the LiDAR sees an end again, the pose jumps back by what it has drifted."""
    along = lambda t: 0.01 + 0.05 * np.clip(t - 6, 0, 10) * (t < 20)          # 5 cm per second for 10 s, then it keeps the 0.5 m until 20 s
    rig = Rig()
    rig.feed(0, 26, sigma=along)
    stub = rig.stubs[0]
    kept = lambda a, b: sum(a < t < b for t in stub.stamps)
    assert len(rig.stubs) == 1 and kept(1, 5) >= 7 and kept(7.5, 15) == 0 and kept(16, 18.9) >= 5 and kept(19.1, 20) == 0 and kept(20, 24.9) >= 8
    assert stub.cuts == [np.inf] * 2 and not rig.monitor.status()["0"]["problem"]
    steady = Rig()                                                            # it wavers by 1.3 cm on recordings of a real G1
    steady.feed(0, 12, sigma=lambda t: 0.008 + 0.005 * np.sin(t))
    assert not steady.stubs[0].cuts and len(steady.stubs[0].stamps) == 19     # every image that was due


def test_adoption_waits_for_a_stop_and_never_overwrites_a_file(tmp_path, monkeypatch):
    original, taken = tmp_path / "front.toml", tmp_path / "front_now.toml"
    save_camera(original, CAMERA, {"driver": "v4l2"})
    taken.write_text("mine")
    text = original.read_text()
    monkeypatch.setattr("realtime.runtime.camera_monitor.time.strftime", lambda form: "now")
    walk = Walk()
    rig, watching, no_file = (Rig(MonitorConfig(adopt=a, adopt_after=5.0), walk, {0: str(f)}) for a, f in ((True, original), (False, original), (True, tmp_path / "gone.toml")))
    for r in (rig, watching, no_file):
        r.feed(STOP - 25, STOP)
        assert all(u is CAMERA for u in r.used) and len(r.said) == 1 and r.monitor.status()["0"]["warning"]
        r.feed(STOP, STOP + 4)
    assert watching.used[-1] is CAMERA and len(watching.said) == 1 and not watching.monitor.status()["0"]["adopted"]
    assert no_file.used[-1] is not CAMERA and "could not be written" in no_file.monitor.status()["0"]["problem"]
    s, new = rig.monitor.status()["0"], rig.used[-1]
    assert json.dumps(s) and len(s["adopted"]) == 1 and s["adopted"][0]["file"] == str(tmp_path / "front_now_1.toml") and not s["warning"]
    d = new.T_imu_cam[:3, 3] - CAMERA.T_imu_cam[:3, 3]
    assert abs(d @ rig.stubs[0].up) < 1e-9 and np.linalg.norm(d) > 0.01 and new.time_offset == pytest.approx(CAMERA.time_offset + 0.01)
    stored, source = load_camera(tmp_path / "front_now_1.toml")
    assert np.allclose(stored.T_imu_cam, new.T_imu_cam, atol=1e-8) and source == {"driver": "v4l2"}
    assert original.read_text() == text and taken.read_text() == "mine" and len(list(tmp_path.iterdir())) == 3


def test_a_tracker_that_is_lost_starts_anew_and_the_alarm_stays_until_it_knows_better():
    rig = Rig(error=np.zeros(8))
    rig.feed(0, 15)
    rig.stubs[0].lost = True
    rig.feed(15, 18)
    assert len(rig.stubs) == 1 and not rig.said          # it may still find its way
    rig.kw |= dict(settled=False, vague=10.0)
    rig.feed(18, 23)
    rig.stubs[1].settled = True                          # an estimate at last, but it could be off by degrees
    rig.feed(23, 25)
    s = rig.monitor.status()["0"]
    assert len(rig.stubs) == 2 and len(rig.said) == 1 and "do not fit" in rig.said[0] and s["warning"] and 9 < s["changes_s_ago"][0] < 11
    rig.stubs[1].vague = 1.0
    rig.feed(25, 26)
    assert not rig.monitor.status()["0"]["warning"] and len(rig.said) == 1 and len(rig.stubs) == 2


def test_an_estimate_that_has_not_settled_raises_no_alarm():
    rig = Rig(settled=False)
    rig.feed(0, 15)
    assert not rig.said and rig.monitor.status()["0"]["finding"] is None
    rig.stubs[0].settled = True
    rig.feed(15, 22)
    assert len(rig.said) == 1 and rig.monitor.status()["0"]["warning"]


def test_an_estimate_that_hovers_around_the_limit_is_reported_once():
    limit, factors = MonitorConfig().max_rotation, []

    def hover(t):
        factors.append(0.8 if factors and factors[-1] > 1 else 1.1)
        rig.stubs[0].error = np.r_[factors[-1] * limit, np.zeros(7)]
    rig = Rig(act=hover, vague=0.1)
    rig.feed(0, 20)
    assert len(rig.said) == 1 and rig.monitor.status()["0"]["warning"] and min(factors) < 1 < max(factors)
    rig.stubs[0].act = lambda t: setattr(rig.stubs[0], "error", np.zeros(8))
    rig.feed(20, 22)
    assert rig.monitor.status()["0"]["finding"] is None


def test_a_failing_tracker_is_reported_and_the_map_goes_on(run):
    _, packets, _ = run

    def broken(t):
        raise RuntimeError("no good")

    rig, server, cam = Rig(act=broken), MapServer(g1.core_config()), g1.forward_camera(64, 48)
    server.monitor = rig.monitor
    rig.monitor.poses = server.poses
    for p in packets:
        server.on_packet(p)
        server.offer_image(0, cam, np.full((48, 64, 3), 90, np.uint8), p.t - 0.05)
        rig.monitor.step()
    s = server.monitor.status()["0"]
    assert s["state"] == "failed" and "no good" in s["problem"] and len(rig.said) == 1 and len(rig.stubs) > 10
    assert server.scan_count == len(packets) and server.color.colored(1) > 0


def test_a_new_session_starts_anew(run):
    _, packets, _ = run
    rig, server, cam = Rig(MonitorConfig(warn_after=3.0)), MapServer(g1.core_config()), g1.forward_camera(64, 48)
    server.monitor = rig.monitor
    rig.monitor.poses = server.poses
    for p in packets + [ScanPacket(**{**packets[0].__dict__, "session": 2.0})]:
        if p.session == 2.0:
            s = rig.monitor.status()["0"]
            assert s["warning"] and s["deviation"]["deg"] > 1 and s["keyframes"] > 10
        server.on_packet(p)
        server.offer_image(0, cam, np.full((48, 64, 3), 90, np.uint8), p.t - 0.05)
        rig.monitor.step()
    s = rig.monitor.status()["0"]
    assert s["state"] == "collecting" and s["keyframes"] == 0 and "deviation" not in s and len(rig.stubs) == 1


def test_the_mapping_process_watches_its_cameras_unless_told_otherwise(run):
    _, packets, _ = run
    prefix, cam = f"mon{os.getpid()}_", g1.forward_camera(64, 48)
    odom, images = contract.ring(contract.ODOM, True, prefix), contract.slot(contract.IMAGE.format(0), True, 64 * 48 * 3, prefix)
    for mode in ("watch", "off"):
        m = Mapping(g1.core_config(), {0: cam}, prefix=prefix, monitor=mode)
        m.step()
        for p in packets[:30]:
            odom.write(p.buffer())
            images.write(np.full((48, 64, 3), 90, np.uint8), t=p.t - 0.05)
            m.step()
        until = time.monotonic() + 10
        while mode == "watch" and not m.status()["cameras"]["0"]["keyframes"] and time.monotonic() < until:
            time.sleep(0.01)
        s, thread = m.status().get("cameras"), m.map.monitor and m.map.monitor.thread
        m.close()
        assert m.map.scan_count == 30 and (s is None if mode == "off" else s["0"]["state"] == "collecting" and s["0"]["keyframes"] and not thread.is_alive())
    odom.close(), images.close()
