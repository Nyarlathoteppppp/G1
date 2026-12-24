"""A learned planner in the real processes: what it is asked, how its answer travels, and who listens to it. No network weights."""
import argparse
import os
import re
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from realtime.config import g1
from realtime.geometry import inv, make, rot, transform, yaw_of
from realtime.navigation.navigator import Goal, Guidance, LocalNavigator, NavigatorConfig
from realtime.navigation.reanchor import StampedPath
from realtime.runtime import app, contract
from realtime.runtime.front import FrontEnd
from realtime.runtime.map_server import MapServer
from realtime.runtime.messages import Prediction, Report
from realtime.runtime.processes import Control, Mapping
from realtime.vision.lingbot_local import HORIZON, PlannerModel
from realtime.vision.remote import RemoteModel
from realtime.vision.worker import ModelWorker, SlowModel, WorkerConfig

from .conftest import feed
from .test_safety_and_planner import Room

PREFIX = f"paths{os.getpid()}_"
PICTURE = np.full((48, 64, 3), 7, np.uint8)


class Model(SlowModel):
    """Notes what it is asked and gives the answers it is given."""

    def __init__(self, clock=time.monotonic):
        super().__init__(SimpleNamespace(name="stub", max_age=1.6), clock)
        self.asked, self.reply = [], None

    def _put(self, array, head):
        self.asked.append((head["t_obs"], array, head["request"]))
        return True

    def _take(self):
        item, self.reply = self.reply, None
        return item

    def _run(self):
        self.state = "ready"


def under_way(run, model, scans=40):
    """A mapping half with a task. Its map lies differently from the odometry."""
    m = feed(MapServer(g1.core_config()), run[1][:scans])
    m.apply_corrections(m.backend.move(make(rot("z", 0.5), [3.0, -2.0, 0.0])))
    m.ask_for_paths(model)
    cam = g1.forward_camera(64, 48)
    cam.time_offset = 0.02
    return m, cam


def go(m, x=6.0, y=0.5):
    """`x`, `y`: odometry frame."""
    goal = m.planner.go_to(transform(m.backend.T_map_odom, np.array([[x, y, 0.0]]))[0, :2])
    m.background(1e3)
    assert len(m.planner.path) > 2
    return goal


def test_it_is_asked_with_pose_and_route_of_the_moment_of_the_picture(run):
    model, packets = Model(), run[1]
    m, cam = under_way(run, model)
    t = packets[40].t - 0.03
    goal = go(m)
    m.offer_image(0, cam, PICTURE, t - cam.time_offset)
    assert not model.asked                                                       # nobody knows yet where the robot was then
    m.on_packet(packets[40])
    (t_obs, picture, h), = model.asked
    assert t_obs == pytest.approx(t) and np.array_equal(picture, PICTURE) and h["goal_id"] == goal.id and h["session"] == packets[40].session
    T_imu = m.poses.state_at(t)[0]
    T, body = T_imu @ packets[40].T_imu_body, np.reshape(h["T_odom_body"], (4, 4))
    np.testing.assert_allclose(body[2, :3], [0, 0, 1], atol=1e-6)                # levelled, on the ground
    np.testing.assert_allclose(body[:3, 3], [*T[:2, 3], T_imu[2, 3] + packets[40].ground_offset], atol=1e-5)
    assert yaw_of(body) == pytest.approx(yaw_of(T), abs=1e-5)
    np.testing.assert_allclose(np.reshape(h["T_odom_cam"], (4, 4)), T_imu @ cam.T_imu_cam, atol=1e-5)
    route, known = np.array(h["route"]), transform(inv(m.backend.T_map_odom), np.column_stack([m.planner.path, np.zeros(len(m.planner.path))]))[:, :2]
    dense = np.concatenate([np.linspace(a, b, 50) for a, b in zip(known[:-1], known[1:])])
    assert max(np.linalg.norm(dense - p, axis=1).min() for p in route) < 0.02    # it is the route, in the frame of the odometry
    assert np.linalg.norm(route - body[:2, 3], axis=1).min() < 0.3 and np.linalg.norm(np.diff(route, axis=0), axis=1).sum() > 3.0


def test_it_is_only_asked_when_there_is_somewhere_to_go(run):
    model, packets = Model(), run[1]
    m, cam = under_way(run, model)
    m.offer_image(0, cam, PICTURE, packets[39].t - 0.05)
    m.on_packet(packets[40])
    assert not model.asked
    go(m)
    m.offer_image(0, cam, PICTURE, packets[40].t - 0.05)
    assert len(model.asked) == 1
    m.offer_image(1, cam, PICTURE, packets[40].t - 0.04)                         # the other camera sees something else
    assert len(model.asked) == 1
    m.cancel(1e3)
    m.offer_image(0, cam, PICTURE, packets[40].t - 0.03)
    assert len(model.asked) == 1


def test_only_the_newest_picture_waits_for_its_pose(run):
    model, packets = Model(), run[1]
    m, cam = under_way(run, model)
    go(m)
    for d in (0.08, 0.05, 0.03):
        m.offer_image(0, cam, PICTURE, packets[40].t - d)
    m.on_packet(packets[40])
    assert [a[0] for a in model.asked] == [pytest.approx(packets[40].t - 0.01)]
    m.offer_image(0, cam, PICTURE, packets[0].t - 100.0)                         # nobody will ever know where that was
    m.on_packet(packets[41])
    m.offer_image(0, cam, PICTURE, packets[41].t - 0.05)
    assert len(model.asked) == 2


def test_pictures_that_are_newer_than_the_scan_do_not_keep_the_others_waiting(run):
    """A camera is faster than the LiDAR, so there is always a picture whose pose is not known yet."""
    model, packets = Model(), run[1]
    m, cam = under_way(run, model)
    go(m)
    for p in packets[40:46]:
        for d in (-0.07, -0.04, -0.01, 0.02, 0.05):
            m.offer_image(0, cam, PICTURE, p.t + d - cam.time_offset)
        m.on_packet(p)
    assert len(model.asked) == 6 and np.allclose([p.t - a[0] for p, a in zip(packets[40:46], model.asked)], 0.01)      # the newest that the scan covers


def answer(T, points, t=5.0, **request):
    out = np.column_stack([points, np.zeros((len(points), 5))]).astype(np.float32)
    head = {"id": 1, "t_obs": t, "submitted": t, "request": {"T_odom_body": T.ravel().tolist(), "goal_id": 3, "session": 1.0, **request},
            "info": {"confidence": 0.8}, "infer_ms": 5.0, "queue_ms": 1.0}
    return head, out


def test_the_answer_keeps_time_and_place_of_the_picture(run):
    model = Model(clock=lambda: 5.4)
    m, _ = under_way(run, model, 5)
    assert m.paths.answer() is None
    T, points = make(rot("z", 0.7), [2.0, 1.0, 0.1]), np.column_stack([np.linspace(0.25, 2.5, HORIZON), np.linspace(0, 0.5, HORIZON)])
    model.reply = answer(T, points)
    p = Prediction.read(m.paths.answer().buffer())
    assert p.session == 1.0 and p.path.t_obs == 5.0 and p.path.goal_id == 3 and p.path.confidence == 0.8
    np.testing.assert_allclose(p.path.points_odom[:, :2], transform(T, np.column_stack([points, np.zeros(HORIZON)]))[:, :2], atol=1e-6)
    model.reply = answer(T, points, t=3.0)                                       # older than anybody could use
    assert m.paths.answer() is None


def test_the_control_process_takes_predictions_of_its_own_odometry():
    c = Control(g1.core_config(), prefix=PREFIX).start()
    slot = contract.slot(contract.PREDICTION, True, prefix=PREFIX)
    try:
        def send(session, goal_id):
            path = StampedPath(time.monotonic(), np.array([[0.5, 0.0], [1.0, 0.1]]), np.eye(4), goal_id=goal_id)
            slot.write(Prediction(session, path).buffer())
            time.sleep(0.8)                                                      # a new channel is looked for twice per second
        send(c.front.session - 5.0, 1)
        assert c.front.prediction is None
        send(c.front.session, 2)
        assert c.front.prediction.goal_id == 2 and c.front.prediction.points_odom.shape == (2, 3)
    finally:
        slot.close(), c.close()


def walk(follow, prediction):
    """A box stands in the middle of the way, so that both sides are equally good."""
    c = NavigatorConfig()
    if follow is not None:
        c.follow_model = follow
    nav = LocalNavigator(c)
    nav.accept(Guidance(10.0, np.eye(4), Goal(1, np.array([2.8, 0.0])), np.column_stack([np.linspace(0, 2.8, 29), np.zeros(29)])))
    return nav.step(10.0, Room().box(1.2, -0.3, 1.5, 0.3).view(), np.eye(4), np.array([0.3, 0.0, 0.0]), 0.1, prediction)


def around(side):
    x = np.linspace(0.25, 2.5, 10)
    return StampedPath(9.6, np.column_stack([x, side * 0.75 * np.sin(np.pi * x / 2.5)]), np.eye(4), goal_id=1)


def test_a_suggestion_is_only_compared_unless_somebody_wants_it_followed():
    left, right = around(1), around(-1)
    alone = walk(None, None).command
    for path in (left, right):
        o = walk(None, path)
        assert o.prior.reason == "ok" and np.array_equal(o.command, alone)
    aside = [np.asarray(walk(0.6, path).local_path)[-1][1] for path in (left, right)]
    assert aside[0] > 0.4 and aside[1] < -0.4


def test_only_the_simulation_follows_a_model_without_being_asked():
    pytest.importorskip("mujoco")
    from realtime.simulation.closed_loop import ClosedLoop, RunConfig
    from realtime.simulation.world import SCENES
    from realtime.vision.lingbot_local import OraclePredictor

    used = [ClosedLoop(SCENES["office"](), RunConfig(**kw), predictor=p).core.front.nav.cfg.follow_model
            for p, kw in ((None, {}), (OraclePredictor(), {}), (OraclePredictor(), {"follow_model": 0.0}))]
    assert used == [0.0, 0.6, 0.0]


def test_the_operator_sees_what_the_model_suggests():
    f = FrontEnd(g1.core_config(), session=1.0)
    assert Report.read(f.report(10.0).buffer()).model is None
    f.prediction = around(1)
    f.commit(walk(None, f.prediction), 10.0)
    r = Report.read(f.report(10.0).buffer())
    assert r.model == {"reason": "ok", "age": 0.4, "followed": False} and len(r.model_path) > 3
    f.prediction.goal_id = 9
    f.commit(walk(None, f.prediction), 10.0)
    r = Report.read(f.report(10.0).buffer())
    assert r.model["reason"] == "other_goal" and r.model_path is None


def test_the_viewer_gets_the_suggestion(run):
    """The local half tells the other one, which draws it into the map."""
    sync_client = pytest.importorskip("websockets.sync.client")
    from realtime.visualization import live
    from realtime.visualization import protocol as pr

    m = Mapping(g1.core_config(), {}, lambda core: live.LiveView(core, port=0), prefix=f"{PREFIX}v_", monitor="off")
    try:
        feed(m.map, run[1][:12])
        m.map.apply_corrections(m.map.backend.move(make(rot("z", 0.5), [3.0, -2.0, 0.0])))
        m.map.planner.go_to(np.array([6.0, 0.5]))
        way = transform(run[1][11].T_odom_imu, np.array([[0.3, 0.0, 0.0], [1.0, 0.0, 0.0], [1.5, 0.2, 0.0]]))[:, :2]
        m.map.report = Report(1.0, 1, "goto", model={"reason": "ok", "age": 0.5, "followed": False}, model_path=way)
        with sync_client.connect(f"ws://127.0.0.1:{m.view.port}/ws", max_size=None, compression=None) as page:
            seen, end = {}, time.monotonic() + 10
            while {pr.Type.SCENE, pr.Type.STATUS} - set(seen) and time.monotonic() < end:
                m.view.update(time.monotonic())
                kind, seq, _ = pr.parse_header(data := page.recv(timeout=5))
                seen[kind] = data
                page.send(seq.to_bytes(4, "little"))
        drawn = pr.decode_scene(seen[pr.Type.SCENE])["model_path"]
        np.testing.assert_allclose(drawn[:, :2], transform(m.map.backend.T_map_odom, np.column_stack([way, np.zeros(3)]))[:, :2], atol=1e-4)
        assert pr.decode_json(seen[pr.Type.STATUS])["model"] == {"reason": "ok", "age": 0.5, "followed": False}
    finally:
        m.close()


def test_the_page_has_words_for_every_verdict():
    from realtime.navigation import reanchor
    from realtime.visualization import live

    verdicts = set(re.findall(r'Reanchored\([^"]*"(\w+)"\)', Path(reanchor.__file__).read_text())) - {"none"}
    words = re.search(r"const SUGGESTION = \{(.*?)\};", Path(live.__file__).with_name("viewer.html").read_text(), re.S)[1]
    assert "expired" in verdicts and verdicts == set(re.findall(r"(\w+): '", words)) - {""}


def test_verdicts_are_counted(run, monkeypatch):
    f = FrontEnd(g1.core_config(), session=1.0)
    f.snapshot = SimpleNamespace(local=None, t=9.9)
    monkeypatch.setattr(f, "body_pose", lambda t: (np.eye(4), np.zeros(3), 0.0))
    monkeypatch.setattr(f.nav, "step", lambda *a: SimpleNamespace(prior=SimpleNamespace(reason="expired")))
    f.plan(10.0)
    assert "model_expired" not in f.lat.summary()["events"]                      # there is no model
    f.prediction = object()
    f.plan(10.0), f.plan(10.1)
    assert f.lat.summary()["events"]["model_expired"] == 2


def test_the_mapping_process_asks_a_model_in_another_process(run):
    """`route_model` answers with the route itself. The times of the run are not those of the clock, so nothing may expire."""
    prefix = f"{PREFIX}m_"
    cam = g1.forward_camera(64, 48)
    model = ModelWorker(WorkerConfig("route", "realtime.vision.lingbot_local:route_model", {"delay": 0.02}, max_age=1e12, input_bytes=1 << 16))
    m = Mapping(g1.core_config(), {0: cam}, prefix=prefix, monitor="off", path_model=model)
    slot = contract.slot(contract.PREDICTION, prefix=prefix)
    try:
        assert model.wait_ready(30)
        packets = run[1]
        feed(m.map, packets[:40])
        goal = m.map.planner.go_to(np.array([6.0, 0.5]))
        m.map.background(1e3)
        m.map.offer_image(0, cam, PICTURE, packets[40].t - 0.05)
        m.map.on_packet(packets[40])
        end, item = time.monotonic() + 10, None
        while item is None and time.monotonic() < end:
            m.step()
            item = slot.read()
        p = Prediction.read(item[1])
        assert p.session == packets[40].session and p.path.goal_id == goal.id and p.path.t_obs == pytest.approx(packets[40].t - 0.05)
        route = m.map.planner.path
        dense = np.concatenate([np.linspace(a, b, 50) for a, b in zip(route[:-1], route[1:])])
        assert max(np.linalg.norm(dense - q, axis=1).min() for q in p.path.points_odom[:, :2]) < 0.05
        assert m.status()["path_model"]["results"] == 1
    finally:
        slot.close(), m.close()
    assert model.state == "stopped"


# ---- how the operator chooses it --------------------------------------------------------------------
@pytest.mark.parametrize("flags, weight", [([], 0.0), (["--follow-model"], 0.6)])
def test_the_operator_decides_whether_it_is_followed(monkeypatch, flags, weight):
    seen = []

    class Started(Exception):
        pass

    def control(config, *_):
        seen.append(config.navigator.follow_model)
        raise Started
    monkeypatch.setattr(app, "_stop_event", lambda: None)
    monkeypatch.setattr("realtime.runtime.processes.Control", control)
    with pytest.raises(Started):
        app.main(["control", *flags])
    assert seen == [weight]


def options(**kw):
    return argparse.Namespace(**{**dict(path_model="", path_model_python="", detector="", detector_python="", detector_threads=3), **kw})


def test_the_processes_get_what_is_theirs(monkeypatch):
    started = {}
    monkeypatch.setattr(app.Child, "start", lambda self: started.update({self.name: self.args}))
    monkeypatch.setattr(app, "_stop_event", lambda: SimpleNamespace(wait=lambda t: True))
    app.main(["run", "--prefix", PREFIX, "--camera", "forward", "--path-model", "tcp://gpu:7802", "--path-model-python", "/opt/py", "--follow-model"])
    assert "--follow-model" in started["control"] and "--follow-model" not in started["mapping"]
    for flag, value in (("--path-model", "tcp://gpu:7802"), ("--path-model-python", "/opt/py")):
        assert started["mapping"][started["mapping"].index(flag) + 1] == value


@pytest.mark.parametrize("flags, complaint", [
    (["--path-model", "route"], "--camera"), (["--detector", "color"], "--camera"),
    (["--camera", "forward", "--path-model", "tcp://gpu"], "HOST:PORT"), (["--camera", "forward", "--detector", "/no/such/weights"], "/no/such/weights")])
def test_a_model_that_cannot_work_is_reported_before_anything_starts(monkeypatch, flags, complaint):
    monkeypatch.setattr(app.Child, "start", lambda self: pytest.fail("started"))
    for command in ("run", "mapping"):
        with pytest.raises(SystemExit, match=complaint):
            app.main([command, "--prefix", PREFIX, *flags])


def test_a_model_is_a_directory_or_an_address(tmp_path):
    cam = g1.forward_camera(640, 480)
    assert app.path_model(options(), cam) is None and app.detector_model(options()) is None
    a = app.path_model(options(path_model=str(tmp_path), path_model_python="/opt/py"), cam)
    assert isinstance(a, ModelWorker) and a.cfg.python == "/opt/py" and a.cfg.factory == f"{PlannerModel.__module__}:PlannerModel"
    assert a.cfg.args["backend"] == {"kind": "exported", "directory": str(tmp_path)} and a.cfg.args["camera"]["width"] == 640
    b = app.path_model(options(path_model="tcp://10.0.0.7:7802"), cam)
    assert isinstance(b, RemoteModel) and b.cfg.address == "10.0.0.7:7802" and "backend" not in b.cfg.args and b.cfg.args["camera"] == a.cfg.args["camera"]
    assert app.path_model(options(path_model="route"), cam).cfg.factory.endswith(":route_model")
    d = app.detector_model(options(detector="tcp://gpu:7801"))
    assert isinstance(d, RemoteModel) and d.cfg.name == "detector" and d.cfg.max_age == 20.0
    e = app.detector_model(options(detector=str(tmp_path)))
    assert isinstance(e, ModelWorker) and e.cfg.args == {"weights": str(tmp_path), "threads": 3} and e.cfg.python == sys.executable


def test_the_fastest_engine_of_the_computer_runs_the_exported_graphs(monkeypatch, tmp_path):
    from realtime.vision import lingbot_local as L

    for f in ("vision_640x480_fp16.onnx", "vision_640x480_fp32.onnx", "head_6x300_fp32.onnx"):
        (tmp_path / f).touch()
    monkeypatch.setattr(L, "OnnxBackend", lambda vision, head, threads, providers=("CPU",): ("onnx", vision[-9:-5], head[-9:-5], threads, providers[0]))
    monkeypatch.setattr(L, "OpenVinoBackend", lambda vision, head, threads: ("openvino", vision[-9:-5], head[-9:-5], threads))
    ort = SimpleNamespace(get_available_providers=lambda: ["CUDAExecutionProvider", "CPUExecutionProvider"])
    for modules, expected in (({"onnxruntime": ort, "openvino": object()}, ("onnx", "fp16", "fp32", 3, "CUDAExecutionProvider")),
                              ({"onnxruntime": None, "openvino": object()}, ("openvino", "fp32", "fp32", 3)),
                              ({"onnxruntime": SimpleNamespace(get_available_providers=lambda: ["CPUExecutionProvider"]), "openvino": None}, ("onnx", "fp32", "fp32", 3, "CPU"))):
        for name, module in modules.items():
            monkeypatch.setitem(sys.modules, name, module)
        assert L.exported(str(tmp_path), 3) == expected
    with pytest.raises(FileNotFoundError, match="export_onnx"):
        L.exported(str(tmp_path / "elsewhere"))


def test_what_the_robot_tells_about_its_camera_is_enough_to_build_the_planner(monkeypatch):
    """Everything goes through JSON on its way to the other machine."""
    import json

    from realtime.vision import lingbot_local as L

    class Backend:
        def __init__(self, directory):
            assert directory == "d"

        def encode(self, pixels):
            return np.zeros((300, L.VISION_WIDTH), np.float32)

        def head(self, route, features, metadata):
            return np.column_stack([route[1:HORIZON + 1, :2], np.zeros(HORIZON)]), np.zeros((HORIZON, 3)), np.zeros(HORIZON)
    monkeypatch.setitem(L.BACKENDS, "exported", Backend)
    cam = g1.forward_camera(640, 480)
    args = json.loads(json.dumps(app.path_model(options(path_model="d"), cam).cfg.args | {"backend": {"kind": "exported", "directory": "d"}}))
    p = PlannerModel(**args).planner
    np.testing.assert_allclose(p.camera.K, cam.K)
    np.testing.assert_allclose(p.T_body_cam, g1.T_BODY_IMU @ cam.T_imu_cam)
