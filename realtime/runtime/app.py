"""Starts and supervises the processes of the system, and talks to them.

    python -I -m realtime.runtime.app run --sim office --camera forward --viewer     # simulated robot, real processes
    python -I -m realtime.runtime.app run --replay LOG --viewer                      # recorded sensors
    python -I -m realtime.runtime.app run --viewer --record LOG                      # next to a running `realtime.g1_adapter`
    python -I -m realtime.runtime.app run --camera front.toml --viewer --record LOG  # the same with a live camera
    python -I -m realtime.runtime.app camera front.toml --create                     # describe the connected camera in a file
    python -I -m realtime.runtime.app goto 3.0 1.5        # map coordinates [m]
    python -I -m realtime.runtime.app find "fire extinguisher"    # needs `run --camera ... --detector WEIGHTS`
    python -I -m realtime.runtime.app forbid "glass wall" 2.0 -1.5 2.0 1.5    # a line it must not cross; three or more points are an area
    python -I -m realtime.runtime.app arm | disarm | cancel | explore [label] | allow NAME | save DIR | status
    python -I -m realtime.runtime.app record LOG | info LOG

Arming only opens the safety gate of this program. Whether a command reaches a real robot is decided by the adapter,
which runs in shadow mode unless every condition of docs/realtime/g1-adapter.md is met. Simulation and replay use
channels of their own (`--prefix sim_`, `--prefix replay_`), so their commands can never reach the adapter.
"""
from __future__ import annotations

import argparse
import json
import os
import re
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

import numpy as np

from realtime.runtime import contract
from realtime.runtime.links import Lock, ask
from realtime.runtime.map_files import INDEX, keep_earlier, put_away, read_index

ROOT = str(Path(__file__).resolve().parents[2])


# ---- children ---------------------------------------------------------------------------------------
def _stop_event() -> threading.Event:
    """Set when the program shall end, also when its terminal is closed, unless `nohup` has asked not to."""
    stop = threading.Event()
    for s in (signal.SIGTERM, signal.SIGINT, signal.SIGHUP):
        if signal.getsignal(s) is not signal.SIG_IGN:
            signal.signal(s, lambda *_: stop.set())
    return stop


def _write(log: str | None, name: str, data: dict) -> None:
    if log:
        Path(log, name + ".json").write_text(json.dumps(data, ensure_ascii=False, indent=1, default=str))


def control(a: argparse.Namespace) -> int:
    from realtime.config import g1
    from realtime.navigation.navigator import FOLLOW_MODEL

    from .processes import Control, ControlConfig

    stop = _stop_event()
    cfg = g1.limit_speed(g1.core_config(), a.max_speed, a.max_turn)
    if a.follow_model:
        cfg.navigator.follow_model = FOLLOW_MODEL
    c = Control(cfg, ControlConfig(need_robot=not a.no_robot_state), a.prefix).start()
    while not stop.wait(0.2) and not c.threads.stop.is_set():
        pass
    status = c.status()
    c.close()
    _write(a.log, "control", {"status": status, **c.lat.summary()})
    if c.threads.error is not None:
        print(f"control process ended: {c.threads.error!r}", file=sys.stderr, flush=True)
        return 1
    return 0


def camera(a: argparse.Namespace) -> int:
    from realtime.sensors.camera_file import load_camera

    from .camera import CameraProcess, describe

    if a.create:
        print(describe(a.file, a.serial, tuple(a.size), a.fps, a.mount), flush=True)
        return 0
    cam, source = load_camera(a.file)
    stop, p = _stop_event(), CameraProcess(cam, source, a.index, a.prefix)
    try:
        p.run(stop)
        _write(a.log, f"camera_{a.index}", p.status())
    finally:
        p.close()
    return 0


REMOTE = "tcp://"             # a model on another machine, see realtime/vision/remote.py


def check_models(a: argparse.Namespace) -> None:
    for flag, where, stand_in in (("--detector", a.detector, "color"), ("--path-model", a.path_model, "route")):
        if where and not a.camera:
            raise SystemExit(f"{flag} needs a --camera")
        if where and where.startswith(REMOTE) and not re.fullmatch(r".+:\d+", where[len(REMOTE):]):
            raise SystemExit(f"{flag} {where}: an address is {REMOTE}HOST:PORT")
        if where and where != stand_in and not where.startswith(REMOTE) and not Path(where).is_dir():
            raise SystemExit(f"{flag}: there is no directory {where}")


def detector_model(a: argparse.Namespace):
    """The model behind `find`."""
    from realtime.vision.remote import RemoteConfig, RemoteModel
    from realtime.vision.worker import ModelWorker, WorkerConfig

    patience = dict(timeout=20.0, max_age=20.0)               # the search waits for the answer, and knows where the picture was taken
    if not a.detector:
        return None
    if a.detector.startswith(REMOTE):
        return RemoteModel(RemoteConfig(a.detector[len(REMOTE):], "detector", **patience))
    if a.detector == "color":                                 # stand-in for the simulation
        factory, args = "realtime.simulation.detector:ColorModel", {}
    else:
        factory, args = "realtime.vision.open_vocabulary:DetectorModel", {"weights": str(Path(a.detector).resolve()), "threads": a.detector_threads}
    return ModelWorker(WorkerConfig("detector", factory, args, a.detector_python or sys.executable, start_timeout=300.0, threads=a.detector_threads, **patience))


def path_model(a: argparse.Namespace, cam):
    """The learned local planner. `cam`: the camera whose pictures it gets."""
    from realtime.config import g1
    from realtime.vision.remote import RemoteConfig, RemoteModel
    from realtime.vision.worker import ModelWorker, WorkerConfig

    if not a.path_model:
        return None
    args = {"camera": {"name": cam.name, "width": cam.width, "height": cam.height, "K": np.ravel(cam.K).tolist(), "D": np.ravel(cam.D).tolist(), "model": cam.model},
            "T_body_cam": (g1.T_BODY_IMU @ cam.T_imu_cam).ravel().tolist()}
    if a.path_model.startswith(REMOTE):
        return RemoteModel(RemoteConfig(a.path_model[len(REMOTE):], "path", args))
    kind = "PlannerModel"
    if a.path_model == "route":                               # stand-in without weights
        kind = "route_model"
    else:
        args["backend"] = {"kind": "exported", "directory": str(Path(a.path_model).resolve())}
    return ModelWorker(WorkerConfig("path", "realtime.vision.lingbot_local:" + kind, args, a.path_model_python or sys.executable))


def mapping(a: argparse.Namespace) -> int:
    from realtime.config import g1
    from realtime.sensors.camera_file import named_camera
    from realtime.vision.open_vocabulary import RemoteDetector

    from .processes import Mapping

    check_models(a)
    stop = _stop_event()
    view = None
    if a.viewer:
        from realtime.visualization.live import LiveView

        view = lambda core: LiveView(core, a.host, a.port, source=a.source)
    cameras = {i: named_camera(name, a.camera_size) for i, name in enumerate(a.camera)}
    eyes, paths = detector_model(a), path_model(a, cameras.get(0))
    files = {i: name for i, name in enumerate(a.camera) if Path(name).suffix == ".toml"}
    m, failed = Mapping(g1.core_config(), cameras, view, a.prefix, a.map, a.autosave, a.autosave_period, eyes and RemoteDetector(eyes), a.resume, a.camera_monitor, files, paths), True
    if m.view is not None:
        print("viewer:", m.view.url, flush=True)
    try:
        m.run(stop)
        failed = False
        if a.save:
            m.save(a.save)
        _write(a.log, "mapping", {"status": m.status(), **m.lat.summary()})
    finally:
        m.close(failed)
    return 0


def record(a: argparse.Namespace) -> int:
    from . import recorder

    stop = _stop_event()
    r = recorder.Recorder(a.path, recorder.SENSORS + recorder.DECISIONS + ((contract.ODOM,) if a.with_odometry else ()), a.prefix, keep=a.keep)
    try:
        r.run(stop)
    finally:
        r.close()
    print(f"recorded {r.bytes / 1e6:.1f} MB: {dict(r.counts)}", flush=True)
    return 0


def play(a: argparse.Namespace) -> int:
    from .recorder import Player

    p = Player(a.path, a.prefix)
    try:
        p.run(_stop_event())
    finally:
        p.close()
    return 0


def info(a: argparse.Namespace) -> int:
    from .recorder import info

    print(json.dumps(info(a.path), ensure_ascii=False, indent=1))
    return 0


# ---- parent -----------------------------------------------------------------------------------------
class Child:
    """One process, restarted with growing delay when it ends by itself. It is told to end when this one dies, however that
    happens: a robot must not walk on when nobody can restart its processes any more."""

    def __init__(self, name: str, args: list[str], restart: bool = True, nice: int = 0, python: str = sys.executable):
        self.name, self.args, self.restart, self.nice, self.python = name, args, restart, nice, python
        self.process: subprocess.Popen | None = None
        self.revive = None                   # returns the arguments for the next one, given how long the last one has lived [s]
        self.starts, self.began, self._lived, self._delay, self._due = 0, 0.0, 0.0, 0.5, 0.0

    def start(self) -> None:
        if self.starts and self.revive is not None:
            self.args = self.revive(self._lived)
        self.began = time.monotonic()
        code = (f"import ctypes, os, signal, sys; ctypes.CDLL(None).prctl(1, signal.SIGTERM); os.getppid() == {os.getpid()} or sys.exit(1); "      # 1: PR_SET_PDEATHSIG
                f"sys.path.insert(0, {ROOT!r}); sys.argv = sys.argv[1:]; import runpy; runpy.run_module(sys.argv[0], run_name='__main__', alter_sys=True)")
        self.process = subprocess.Popen([self.python, "-I", "-c", code, *self.args], start_new_session=False)
        self.starts += 1
        if self.nice:
            try:
                os.setpriority(os.PRIO_PROCESS, self.process.pid, self.nice)
            except OSError:
                pass

    def check(self, now: float) -> str | None:
        """Returns a message when something has happened."""
        if self.process is None:
            if self.restart and now >= self._due:
                self.start()
                return f"{self.name} restarted"
            return None
        code = self.process.poll()
        if code is None:
            return None
        self._lived = now - self.began
        if self._lived > 60.0:
            self._delay = 0.5
        self.process, self._due, self._delay = None, now + self._delay, min(self._delay * 2, 10.0)
        return f"{self.name} ended with code {code}"


def end_all(children: list[Child], timeouts: dict[str, float]) -> None:
    """Tells all of them at once, so that the robot does not walk on while the map is being written, and then waits."""
    alive = [c for c in children if c.process is not None and c.process.poll() is None]
    for c in alive:
        c.process.send_signal(signal.SIGCONT)              # a stopped process would never see the next signal
        c.process.terminate()
    start = time.monotonic()
    for c in alive:
        try:
            c.process.wait(max(0.0, start + timeouts.get(c.name, 8.0) - time.monotonic()))
        except subprocess.TimeoutExpired:
            print(f"{c.name} did not end in time and was killed", flush=True)
            c.process.kill()
            c.process.wait()


class Revival:
    """Arguments for a mapping process that follows one that has died: it goes on from the last autosave. When two in a row have
    died soon after they had begun with it, the map itself may be the reason. Then it is put away and the work goes on without."""

    SOON = 20.0                              # [s]

    def __init__(self, args: list[str], autosave: str | None):
        self.args, self.autosave, self._used, self._failed = args, Path(autosave) if autosave else None, False, 0
        self._before, self._began = self._index(), time.time()

    def _index(self) -> str | None:
        try:
            return (self.autosave / INDEX).read_text() if self.autosave else None
        except OSError:
            return None

    def _newest(self, name: str) -> str:
        """The calibration that a mapping process of this run has adopted for this camera, see `CameraMonitor`."""
        from realtime.sensors.camera_file import load_camera

        p, new = Path(name), []
        for q in p.parent.glob("*" + p.suffix) if p.suffix == ".toml" else ():
            if q.stem.startswith(p.stem) and re.fullmatch(r"(_\d{8}_\d{6}(_\d+)?)+", q.stem[len(p.stem):]) and (t := q.stat().st_mtime) > self._began:
                try:
                    load_camera(q)
                    new.append((t, str(q)))
                except Exception:                # the process has died while it wrote it
                    pass
        return max(new)[1] if new else name

    def __call__(self, lived: float) -> list[str]:
        args = [self._newest(v) if before == "--camera" else v for before, v in zip(["", *self.args], self.args)]
        self._failed = self._failed + 1 if self._used and lived < self.SOON else 0
        if self._failed == 2:
            self._used, self._failed = False, 0
            print(f"the mapping process does not survive with its autosave, which is kept as {put_away(self.autosave)}", flush=True)
            return args
        self._used = self._index() not in (None, self._before)
        return args + (["--resume", str(self.autosave)] if self._used else [])


def one_depth_camera(names: list[str]) -> None:
    """There is one channel for the points before the feet; two cameras would take it from each other in turn."""
    from realtime.sensors.camera_file import load_camera

    found = [n for n in names if Path(n).suffix == ".toml" and "depth" in load_camera(n)[1]]
    if len(found) > 1:
        raise SystemExit(f"{' and '.join(found)} both have a table [source.depth]: keep it for the camera that sees the floor before the feet")


def run(a: argparse.Namespace) -> int:
    if a.sim or a.replay:                    # never on the channels an adapter may be listening to
        a.prefix = {contract.PREFIX: "sim_" if a.sim else "replay_"}.get(a.prefix, a.prefix)
    lock = Lock(f"{a.prefix}run")            # before anything is touched that belongs to the one that is running
    try:
        return _run(a)
    finally:
        lock.close()


def _run(a: argparse.Namespace) -> int:
    one_depth_camera(a.camera)
    check_models(a)
    if a.map and not read_index(a.map)["maps"]:
        raise SystemExit(f"{a.map} holds no map")
    if a.autosave and not (a.map and Path(a.map).resolve() == Path(a.autosave).resolve()) and (kept := keep_earlier(a.autosave)):
        print(f"the autosave of an earlier run is kept as {kept}", flush=True)
    if a.log:
        Path(a.log).mkdir(parents=True, exist_ok=True)
    common = ["--prefix", a.prefix] + (["--log", a.log] if a.log else [])
    me = "realtime.runtime.app"
    mapping_args = [me, "mapping", *common, "--host", a.host, "--port", str(a.port)]
    for flag, value in (("--map", a.map), ("--save", a.save), ("--autosave", a.autosave), ("--autosave-period", str(a.autosave_period)), *(("--camera", c) for c in a.camera),
                        ("--source", f"仿真 {a.sim}" if a.sim else f"回放 {Path(a.replay).name}" if a.replay else "G1"),
                        ("--camera-monitor", a.camera_monitor),
                        ("--detector", a.detector), ("--detector-python", a.detector_python), ("--detector-threads", str(a.detector_threads)),
                        ("--path-model", a.path_model), ("--path-model-python", a.path_model_python)):
        mapping_args += [flag, value] if value else []
    mapping_args += ["--camera-size", *map(str, (320, 240) if a.sim else a.camera_size)] + (["--viewer"] if a.viewer else [])
    children = [Child("control", [me, "control", *common] + (["--no-robot-state"] if a.no_robot_state else []) + (["--follow-model"] if a.follow_model else [])
                      + [x for flag, v in (("--max-speed", a.max_speed), ("--max-turn", a.max_turn)) if v is not None for x in (flag, str(v))], nice=-10), Child("mapping", mapping_args, nice=5)]

    children[1].revive = Revival(mapping_args, a.autosave)
    faults = sorted((float(t), kind, name, float(rest[0]) if rest else 0.0) for kind, name, t, *rest in (f.split(":") for f in a.inject))
    if a.sim:
        sim = ["realtime.simulation.live_robot", a.sim, "--seed", str(a.seed), "--duration", str(a.duration), "--prefix", a.prefix]
        sim += (["--camera", a.camera[0]] if a.camera else []) + (["--depth"] if a.depth else []) + (["--no-mission"] if a.no_mission else []) + (["--save", str(Path(a.log, "trace.npz"))] if a.log else [])
        sim += ["--find", a.find] if a.find else []
        children.append(Child("robot", sim, restart=False, nice=-5))
    else:
        for i, name in enumerate(a.camera if not a.replay else ()):
            if Path(name).suffix == ".toml":
                children.append(Child(f"camera_{i}", [me, "camera", name, "--index", str(i), *common]))
    if a.replay:
        children.append(Child("player", [me, "play", a.replay, "--prefix", a.prefix], restart=False))
    if a.record:
        children.insert(2, Child("recorder", [me, "record", a.record, "--prefix", a.prefix] + (["--with-odometry"] if a.with_odometry else []), restart=False, nice=5))
    stop = _stop_event()
    start = time.monotonic()
    for c in children:
        c.start()
    try:
        while not stop.wait(0.05):
            now = time.monotonic()
            for c in children:
                m = c.check(now)
                if m:
                    print(f"[{now - start:7.2f}] {m}", flush=True)
            while faults and now - start >= faults[0][0]:
                _, kind, name, duration = faults.pop(0)
                child = next(c for c in children if c.name == name)
                if child.process is not None:
                    child.process.send_signal({"stop": signal.SIGSTOP, "cont": signal.SIGCONT, "kill": signal.SIGKILL}[kind])
                    print(f"[{now - start:7.2f}] injected {kind} into {name}", flush=True)
                if kind == "stop":
                    faults = sorted(faults + [(now - start + duration, "cont", name, 0.0)])
            if (a.sim or a.replay) and children[-1].process is None:
                break                                      # the simulated robot or the recording has finished
            if not a.sim and now - start > a.duration:
                break
    finally:
        end_all(children, {"mapping": 180.0 if a.save else 30.0})        # a large map takes long to compress
    return 0


def request(a: argparse.Namespace) -> int:
    m, to = {"do": a.command}, "mapping"
    if a.command in ("arm", "disarm"):
        to = "control"
    elif a.command == "goto":
        m.update(x=a.x, y=a.y, yaw=a.yaw, here=a.here)
    elif a.command == "explore":
        m.update(label=a.label, here=a.here)
    elif a.command == "find":
        m.update(phrase=a.phrase, here=a.here)
    elif a.command == "forbid":
        m.update(name=a.name, points=a.points, here=a.here)
    elif a.command == "allow":
        m["name"] = a.name
    elif a.command == "save":
        m["path"] = str(Path(a.path).resolve())
    try:
        if a.command == "status":
            cameras = sorted(p.name[len(a.prefix):-5] for p in Path("/dev/shm").glob(f"{a.prefix}camera_*.sock"))
            answer = {k: ask(k, m, prefix=a.prefix) for k in ("control", "mapping", *cameras)}
        else:
            answer = ask(to, m, 60.0 if a.command == "save" else 2.0, a.prefix)
    except (OSError, TimeoutError) as e:
        print(f"no answer from the {to} process: {e}", file=sys.stderr)
        return 1
    print(json.dumps(answer, ensure_ascii=False, indent=1))
    return 0 if answer.get("ok", True) else 1


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="realtime.runtime.app", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="command", required=True)

    def add(name: str, help: str) -> argparse.ArgumentParser:
        p = sub.add_parser(name, help=help)
        p.add_argument("--prefix", default=contract.PREFIX, help="prefix of the shared-memory channels")
        return p

    r, c, m = add("run", "start everything"), add("control", "control process only"), add("mapping", "mapping process only")
    for p in (r, c, m):
        p.add_argument("--log", help="directory for the latency summaries")
    for p in (r, c):
        p.add_argument("--no-robot-state", action="store_true", help="do not wait for joint and remote data (log replay)")
        p.add_argument("--max-speed", type=float, help="lower the walking speed to this [m/s]")
        p.add_argument("--max-turn", type=float, help="lower the turning rate to this [rad/s]")
        p.add_argument("--follow-model", action="store_true",
                       help="let the path model decide between ways that the planner finds equally good; without this its paths are only compared and shown")
    for p in (r, m):
        p.add_argument("--camera", action="append", default=[], help="camera file, or the drawing `forward` or `factory`; repeat it for a second camera")
        p.add_argument("--camera-size", type=int, nargs=2, default=(640, 480), metavar=("W", "H"))
        p.add_argument("--camera-monitor", default="watch", choices=["watch", "adopt", "off"],
                       help="watch: report when a camera has moved; adopt: also use the new estimate and write it next to the camera file")
        p.add_argument("--viewer", action="store_true", help="serve the live map to a browser")
        p.add_argument("--host", default="127.0.0.1")
        p.add_argument("--port", type=int, default=8765)
        p.add_argument("--map", help="continue the map stored in this directory")
        p.add_argument("--save", help="store the map in this directory at the end; maps in which the robot was not recognised stay beside it")
        p.add_argument("--autosave", help="store the map in this directory regularly; used again if the mapping process crashes")
        p.add_argument("--autosave-period", type=float, default=60.0)
        p.add_argument("--detector", help="makes `find` possible: directory of the OWLv2 weights, or tcp://HOST:PORT of a machine that runs them; `color` is a stand-in for the simulation")
        p.add_argument("--detector-python", help="interpreter with PyTorch and Transformers")
        p.add_argument("--detector-threads", type=int, default=2)
        p.add_argument("--path-model", help="LingBot-Navi local planner: directory of the graphs of realtime/vision/export_onnx.py, or tcp://HOST:PORT of a machine that runs it; "
                                            "`route` is a stand-in without weights")
        p.add_argument("--path-model-python", help="interpreter with ONNX Runtime or OpenVINO")
    m.add_argument("--source", default="")
    m.add_argument("--resume", help="autosave of a mapping process of this run that has died, used instead of --map")
    v = add("camera", "camera process only, or --create")
    v.add_argument("file", help="camera file, see realtime/sensors/camera_file.py")
    v.add_argument("--index", type=int, default=0)
    v.add_argument("--log", help="directory for the latency summary")
    v.add_argument("--create", action="store_true", help="write the file for the connected RealSense camera, with the lens data it reports")
    v.add_argument("--serial", default="")
    v.add_argument("--size", type=int, nargs=2, default=(1280, 720), metavar=("W", "H"))
    v.add_argument("--fps", type=int, default=30)
    v.add_argument("--mount", default="forward", choices=["forward", "factory"], help="drawing to start the calibration from")
    r.add_argument("--sim", help="scene of the simulated robot; without it the adapter provides the data")
    r.add_argument("--replay", help="recording to play instead of live sensors")
    r.add_argument("--record", help="record sensors and decisions into this new directory")
    r.add_argument("--with-odometry", action="store_true", help="also record every ScanPacket (large)")
    r.add_argument("--depth", action="store_true", help="the simulated robot also has its depth camera; a real one is described in its camera file")
    r.add_argument("--seed", type=int, default=0)
    r.add_argument("--duration", type=float, default=float("inf"))
    r.add_argument("--inject", action="append", default=[], metavar="KIND:PROCESS:TIME[:DURATION]",
                   help="fault test: stop (for DURATION seconds) or kill the process control, mapping or robot")
    r.add_argument("--no-mission", action="store_true", help="goals and arming come from the command line")
    r.add_argument("--find", metavar="PHRASE", help="the simulated operator asks for this thing instead of the goal of the scene")
    add("arm", "open the safety gate"), add("disarm", "close it"), add("cancel", "drop the goal"), add("status", "print the state of both processes")
    g, e, f = add("goto", "walk to a point of the map"), add("explore", "search without a goal"), add("find", "look for a thing and walk to it")
    g.add_argument("x", type=float), g.add_argument("y", type=float), g.add_argument("yaw", type=float, nargs="?")
    e.add_argument("label", nargs="?", default=""), f.add_argument("phrase", help="short English noun phrase")
    z = add("forbid", "close a line or an area for the robot, for example glass, which the LiDAR does not see; it belongs to the map and is stored with it")
    z.add_argument("name"), z.add_argument("points", type=float, nargs="+", metavar="X Y", help="two points are a line, three or more the corners of an area, in order")
    for p in (g, z):
        p.add_argument("--here", action="store_true", help="coordinates of the map that is shown now, though the robot has not been recognised in the stored one")
    for p in (e, f):
        p.add_argument("--here", action="store_true", help="start though the robot has not been recognised in the stored map, whose closed areas do not hold yet")
    add("allow", "open what was closed with `forbid`").add_argument("name")
    add("save", "store the map").add_argument("path")
    c = add("record", "record sensors and decisions")
    c.add_argument("path"), c.add_argument("--with-odometry", action="store_true")
    c.add_argument("--keep", type=int, default=0, help="keep only this many segments of 512 MB")
    add("play", "write recorded sensors into the shared memory").add_argument("path")
    add("info", "rates, gaps and delays of a recording").add_argument("path")
    a = ap.parse_args(argv)
    return {"run": run, "control": control, "mapping": mapping, "record": record, "play": play, "info": info, "camera": camera}.get(a.command, request)(a)


if __name__ == "__main__":
    sys.exit(main())
