"""The two processes of the system, connected by shared memory.

    sensors ── imu, scan, robot ──> CONTROL ── command ──> robot adapter
                                    │     ^
                     odom, report   v     │ guidance
    camera ──────── image_k ──────> MAPPING ──> browser

Control: 4 threads with one job each. `sensors` feeds the IMU and the joint angles, `scan` runs the odometry and the
local map, `plan` the local planner, `guard` the safety gate at a fixed rate. No thread waits for another process.
Mapping: one thread; whatever takes long there delays only the map and the route. A second one checks the mounting of the
cameras, see `camera_monitor.py`.

When control stops writing commands, the adapter sends zero and the robot's own command timeout stops it. When mapping
stops, the robot follows the known route for `guidance_timeout`, avoids obstacles meanwhile and then stands still. A
restarted mapping process takes over goal and map frame from the last guidance, and the map from the last autosave.
"""
from __future__ import annotations

import gc
import os
import sys
import threading
import time
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, replace
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from realtime.config import g1
from realtime.geometry import levelled
from realtime.navigation.navigator import Mode
from realtime.runtime import contract
from realtime.safety.supervisor import State
from realtime.sensors.types import CameraModel, LidarScan

from .config import CoreConfig
from .front import FrontEnd
from .latency import LatencyRecorder
from .links import Inbox, Link
from .map_files import put_away
from .map_server import MapServer
from .messages import Guidance, Prediction, Report, ScanPacket

WALKING = (500, 501, 801)          # states of the G1 locomotion service that follow velocity commands


@dataclass
class ControlConfig:
    guard_rate: float = 50.0             # [Hz]
    plan_period: float = 0.1             # longest time between two plans; every new scan triggers one [s]
    imu_wait: float = 0.03               # a scan waits at most this long for the IMU data that belong to it [s]
    need_robot: bool = True              # False: no robot state is available (log replay), its age is not checked


class ThreadGroup:
    """Threads that live and die together: an exception in one of them ends the process, whose silence stops the robot."""

    def __init__(self):
        self.stop = threading.Event()
        self.error: BaseException | None = None
        self._threads: list[threading.Thread] = []

    def start(self, name: str, fn, nice: int = 0) -> None:
        def run():
            if nice:
                try:
                    os.setpriority(os.PRIO_PROCESS, threading.get_native_id(), nice)
                except OSError:              # needs a privilege, see the deployment manual
                    pass
            try:
                fn()
            except BaseException as e:
                self.error = self.error or e
                self.stop.set()
                raise
        t = threading.Thread(target=run, name=name, daemon=True)
        self._threads.append(t)
        t.start()

    def join(self, timeout: float = 2.0) -> None:
        self.stop.set()
        for t in self._threads:
            t.join(timeout)


class Control:
    def __init__(self, config: CoreConfig, control: ControlConfig | None = None, prefix: str = contract.PREFIX):
        self.cfg, self.ctl = config, control or ControlConfig()
        self.inbox = Inbox("control", prefix)
        self.lat = LatencyRecorder()
        self.front = FrontEnd(config, self.lat, session=time.time())
        self.imu, self.scan = Link(contract.IMU, "ring", prefix), Link(contract.SCAN, "ring", prefix)
        self.robot, self.adapter, self.guidance, self.prediction, self.near = (
            Link(k, prefix=prefix) for k in (contract.ROBOT, contract.ADAPTER, contract.GUIDANCE, contract.PREDICTION, contract.NEAR))
        self.odom = contract.ring(contract.ODOM, True, prefix)
        self.report = contract.slot(contract.REPORT, True, prefix=prefix)
        self.command = contract.slot(contract.COMMAND, True, prefix=prefix)
        self.robot_state: contract.RobotState | None = None
        self.adapter_status: dict | None = None
        self._new_scan = threading.Event()
        self._new_imu = threading.Event()
        self._stamp: dict[str, float] = {}
        self.threads = ThreadGroup()

    # ---- threads ------------------------------------------------------------------------------
    def _sensors(self) -> None:
        core = self.front
        while not self.threads.stop.wait(0.002):
            rows = []
            while (m := self.imu.read()) is not None:
                rows.append(m[1])
            if rows:
                core.on_imu(np.concatenate(rows))
                self._new_imu.set()
            m = self.robot.read()
            if m is not None:
                h, q = m
                self.robot_state = s = contract.RobotState(**{k: v for k, v in h.items() if k in contract.RobotState.__dataclass_fields__})
                if len(q) >= 15 and np.isfinite(q[:15]).all():
                    waist = g1.waist_angles(q, s.mode_machine)
                    core.on_feet(s.t, g1.feet_in_imu(q[:12], waist))
                    core.on_waist(g1.body_imu(*waist))
            m = self.near.read()
            if m is not None:
                core.on_depth(m[0]["t"], m[1], np.asarray(m[0]["lens"], float))

    def _scans(self) -> None:
        core = self.front
        while not self.threads.stop.is_set():
            ring = self.scan.poll()
            if ring is None:
                self.threads.stop.wait(0.05)
                continue
            if not ring.wait(0.05, 0.001):
                continue
            item = ring.read()
            if item is None:
                continue
            (t0, t_end, arrival, *_), a = item
            if ring.backlog() >= 2:                  # too slow for the sensor: a gap costs less than a growing delay
                self.lat.count("scan_skipped")
                continue
            taken = time.monotonic()
            self.lat.add("scan_transport", (arrival - t_end) * 1e3)
            end = taken + self.ctl.imu_wait
            while core.last_imu < t_end and time.monotonic() < end:
                self._new_imu.wait(0.005)
                self._new_imu.clear()
            self.lat.add("wait_for_imu", (time.monotonic() - taken) * 1e3)
            _, packet = core.on_scan(LidarScan(t0, t_end, a[:, :3], a[:, 3]))
            self._new_scan.set()
            self.lat.add("scan_to_local_map", (time.monotonic() - t_end) * 1e3)
            if packet is not None:
                b = packet.buffer()
                if b.nbytes <= self.odom.capacity:
                    self.odom.write(b)
                else:
                    self.lat.count("packet_too_large")

    def _plan(self) -> None:
        core = self.front
        while not self.threads.stop.is_set():
            self._new_scan.wait(self.ctl.plan_period)
            self._new_scan.clear()
            m = self.guidance.read()
            if m is not None:
                core.guidance = Guidance.read(m[1])
            m = self.prediction.read()
            if m is not None and (x := Prediction.read(m[1])).session == core.session:
                core.prediction = x.path
            now = time.monotonic()
            out = core.plan(now)
            if out is not None:
                core.commit(out, now)

    def _guard(self) -> None:
        core, period = self.front, 1.0 / self.ctl.guard_rate
        due, last = time.monotonic(), None
        next_report = 0.0
        while not self.threads.stop.is_set():
            now = time.monotonic()
            self.lat.add("guard_jitter", (now - due) * 1e3)
            for m in self.inbox.poll():
                self._operator(m, now)
            r, m = self.robot_state, self.adapter.read()
            if m is not None:
                self.adapter_status = {k: m[0].get(k) for k in ("shadow", "permitted", "reasons", "sent", "last_code", "rpc_ms_p95")}
            a = self.adapter_status or {}
            external = {"executed": not a.get("shadow", False), "refusal": tuple(a["reasons"]) if a.get("permitted") else ()}
            if self.ctl.need_robot:
                external |= {"robot_state_age": np.inf if r is None else now - r.t, "remote_active": bool(r and r.remote_active), "estop": bool(r and r.estop),
                             "controller_ready": bool(r and r.fsm_id in WALKING)}
            s = core.guard(now, **external)
            snap = core.snapshot
            age = np.inf if snap is None else now - snap.t
            self.command.write(np.asarray(s.command, float), **contract.header(contract.CommandHeader(time.monotonic(), s.state.value, min(age, 1e3))))
            if s.state is State.ACTIVE:
                self.lat.add("observation_age", age * 1e3)
            if now >= next_report or (s.state, s.reasons) != last:
                next_report, last = now + 0.1, (s.state, s.reasons)
                report = core.report(now)
                report.adapter = self.adapter_status
                self.report.write(report.buffer())
            due = max(due + period, now)
            self.threads.stop.wait(max(0.0, due - time.monotonic()))

    def _operator(self, m: dict, now: float) -> None:
        core, what = self.front, m.get("do")
        if what == "arm":
            ok = core.safety.arm(now)
            self.inbox.reply(m, {"ok": ok, "armed": ok, "reasons": [] if ok or core.last_safety is None else list(core.last_safety.reasons)})
        elif what in ("disarm", "stop"):
            core.safety.disarm(now)
            self.inbox.reply(m, {"ok": True})
        elif what == "status":
            self.inbox.reply(m, {"ok": True, **self.status()})
        else:
            self.inbox.reply(m, {"ok": False, "error": f"unknown request {what!r}"})

    # ---- life cycle ---------------------------------------------------------------------------
    def start(self) -> "Control":
        sys.setswitchinterval(5e-4)                  # the guard thread must not wait 5 ms for a busy one
        gc.collect()
        gc.freeze()
        t = self.threads
        t.start("sensors", self._sensors, -10)
        t.start("guard", self._guard, -10)
        t.start("scan", self._scans, -5)
        t.start("plan", self._plan, -5)
        return self

    def status(self) -> dict:
        core, r = self.front, self.robot_state
        s = core.snapshot
        return {"index": core.index, "mode": core.nav.mode.value, "safety": core.safety.state.value,
                "reasons": list(core.last_safety.reasons) if core.last_safety else [], "drift_sigma": None if s is None else round(s.drift_sigma, 3),
                "goal_sigma": round(core.guidance.goal_sigma, 3) if core.guidance else None,
                "near_field": core.near.status(), "fsm_id": r.fsm_id if r else None, "adapter": self.adapter_status, "events": core.safety.events[-10:],
                "lost": {k: c.lost for k, l in (("imu", self.imu), ("scan", self.scan)) if (c := l.channel) is not None}}

    def close(self) -> None:
        self.threads.join()
        for c in (self.imu, self.scan, self.robot, self.adapter, self.guidance, self.prediction, self.near, self.odom, self.report, self.command, self.inbox):
            c.close()


class MapView:
    """What the live viewer reads from a `RealtimeCore`, here put together from the messages of the control process."""

    def __init__(self, owner: "Mapping"):
        self._o = owner
        self.lat, self.safety = owner.lat, SimpleNamespace(cfg=owner.cfg.safety)

    color, backend, grid, scan_count, cleared_voxels = (property(lambda s, n=n: getattr(s._o.map, n)) for n in ("color", "backend", "grid", "scan_count", "cleared_voxels"))
    map = property(lambda s: s._o.map)
    local = property(lambda s: s._o.map.packet.local)

    @property
    def last_scan(self):
        p = self._o.map.packet
        return None if p is None else SimpleNamespace(t=p.t, lio=SimpleNamespace(levelled=True))

    def body_pose(self, t: float):
        """Levelled pose at the newest scan, like `FrontEnd.body_pose`."""
        m, p = self._o.map, self._o.map.packet
        s = m.poses.state_at(p.t)
        if s is None:
            return None
        T_wi, v, w, _ = s
        w, L = T_wi[:3, :3] @ w, levelled(T_wi, p.T_imu_body, p.ground_offset)
        v = L[:3, :3].T @ (v + np.cross(w, T_wi[:3, :3] @ p.T_imu_body[:3, 3]))
        return L, np.array([v[0], v[1], w[2]]), 0.0

    @property
    def nav(self):
        plan, r = self._o.map.planner, self._o.map.report
        return SimpleNamespace(goal=plan.goal, mode=Mode(r.mode), frontiers=plan.frontiers)

    @property
    def last_nav(self):
        r = self._o.map.report
        return SimpleNamespace(global_path=self._o.map.planner.path, local_path=r.local_path, command=r.command, observation_age=r.observation_age, note=r.note,
                               prior=None if r.model is None else SimpleNamespace(path=r.model_path))

    adapter, near_field, model = (property(lambda s, n=n: getattr(s._o.map.report, n)) for n in ("adapter", "near", "model"))

    @property
    def last_safety(self):
        r = self._o.map.report
        return SimpleNamespace(state=State(r.safety), reasons=r.reasons)


class _Job:
    """A copy of the map on its way to the disk. `request`: who waits for the answer, None for an autosave."""

    def __init__(self, write, request: dict | None):
        self.write, self.request, self.maps, self.error = write, request, 0, None

    def run(self) -> None:
        try:
            self.maps = self.write()
        except Exception as e:
            self.error = e


class Mapping:
    """`cameras`: camera index -> model. `view`: optional factory of a live view, called with an object that looks like the core.
    `detector`: see `Semantics`, needed for `find`. `stored`: directory of maps to go on with. `resume`: the autosave of a mapping
    process of this run that has died, used instead of it. `monitor`: "watch" the mounting of the cameras, also "adopt" what is
    found, or "off"; `camera_files`: camera index -> file of its calibration. `path_model`: a learned planner, see `PathModel`."""

    def __init__(self, config: CoreConfig, cameras: dict[int, CameraModel] | None = None, view=None, prefix: str = contract.PREFIX,
                 stored: str | None = None, autosave: str | None = None, autosave_period: float = 60.0, detector=None, resume: str | None = None,
                 monitor: str = "watch", camera_files: dict[int, str] | None = None, path_model=None):
        self.cfg = config
        self.inbox = Inbox("mapping", prefix)
        self.lat = LatencyRecorder()
        self._left = self._left_behind(prefix)
        self.map = self._first_map(stored, resume)
        self._searcher = ThreadPoolExecutor(1, "recognise")
        self.map.submit = self._searcher.submit
        self.detector = detector
        if detector is not None:
            self.map.look_with(detector)
        self.prediction = None
        if path_model is not None:
            self.map.ask_for_paths(path_model)
            self.prediction = contract.slot(contract.PREDICTION, True, prefix=prefix)
        self.autosave, self.autosave_period = autosave, autosave_period
        self._next_save = time.monotonic() + autosave_period
        self._saved, self._save_error = None, ""        # time and problem of the last autosave
        self._jobs: deque[_Job] = deque()               # the first one is being written by `_writer`
        self._writer: threading.Thread | None = None
        self.cameras = cameras or {}
        if self.cameras and monitor != "off":
            self.map.watch_cameras(monitor == "adopt", camera_files).start()
        self.odom, self.report = Link(contract.ODOM, "ring", prefix), Link(contract.REPORT, prefix=prefix)
        self.images = {k: Link(contract.IMAGE.format(k), prefix=prefix) for k in self.cameras}
        self.guidance = contract.slot(contract.GUIDANCE, True, prefix=prefix)
        self._next_background = self._next_view = 0.0
        self.source = MapView(self)
        self.view = view(self.source) if view else None

    @staticmethod
    def _left_behind(prefix: str) -> Guidance | None:
        """The last guidance of a mapping process that has died. Its goal and its map frame are still valid while the
        odometry has not been restarted."""
        try:
            s = contract.slot(contract.GUIDANCE, prefix=prefix)
        except (OSError, ValueError):
            return None
        item = s.read()
        s.close()
        try:
            return None if item is None else Guidance.read(item[1])
        except Exception:                               # another version of the program has written it
            return None

    def _first_map(self, stored: str | None, resume: str | None) -> MapServer:
        if resume:
            try:
                return MapServer.load(self.cfg, resume, self.lat, own=True)
            except Exception as e:                      # whatever is wrong with it, the robot needs a map now
                print(f"the autosave cannot be read: {e!r}; it is kept as {put_away(resume)}", file=sys.stderr, flush=True)
        return MapServer.load(self.cfg, stored, self.lat) if stored else MapServer(self.cfg, recorder=self.lat)

    def _first_packet(self, p: ScanPacket) -> None:
        g, self._left = self._left, None
        if g is not None and g.session == p.session:
            self.map.resume(g, time.monotonic())
            self.lat.count("resumed")

    def step(self) -> bool:
        """One round. Returns whether there was anything to do."""
        m, busy = self.map, False
        r = self.report.read()
        if r is not None:
            m.report = Report.read(r[1])
            m.planner.count_on(m.report.goal_id)
        p = self.odom.read()
        if p is not None:
            busy = True
            packet = ScanPacket.read(p[1])
            if m.packet is None:
                self._first_packet(packet)
            m.on_packet(packet)
            self.lat.add("scan_to_map", (time.monotonic() - packet.t) * 1e3)
        for k, link in self.images.items():
            i = link.read()
            if i is not None:
                h, image = i
                if image.shape != (self.cameras[k].height, self.cameras[k].width, 3):      # another resolution than calibrated
                    self.lat.count("image_of_wrong_size")
                    continue
                m.offer_image(k, self.cameras[k], image, h["t"], **{n: h[n] for n in ("exposure", "brightness") if h.get(n)})
        if m.paths is not None and (x := m.paths.answer()) is not None:
            self.prediction.write(x.buffer())
        now = time.monotonic()
        for q in self.inbox.poll():
            self._request(q)
            self._next_background = 0.0
        if now >= self._next_background:
            self._next_background = now + 0.2
            m.background(now)
            self.guidance.write(m.guidance(time.monotonic()).buffer())
        if self.view is not None and now >= self._next_view:
            self._next_view = now + 0.1
            self.view.update(now)
        if self.autosave and now >= self._next_save and not self._jobs and m.packet is not None:
            self._next_save = now + self.autosave_period
            self._store(self.autosave, everything=True)
        self._write_next()
        return busy

    # ---- writing the map to disk --------------------------------------------------------------
    def _store(self, path: str, everything: bool = False, request: dict | None = None) -> "_Job":
        if len(self._jobs) >= 3:
            raise ValueError("the last maps are still being written")      # each one is a copy in memory
        with self.lat.span("store_copy"):
            self._jobs.append(_Job(self.map.storage(path, everything), request))
        return self._jobs[-1]

    def _write_next(self) -> None:
        """One after the other in a thread, because compressing and writing takes seconds. It may be killed at any time."""
        if self._writer is not None:
            if self._writer.is_alive():
                return
            self._writer, job = None, self._jobs.popleft()
            self.lat.count("not_stored" if job.error else "stored")
            if job.error:
                print(f"the map could not be stored: {job.error!r}", file=sys.stderr, flush=True)
            if job.request is not None:
                self.inbox.reply(job.request, {"ok": False, "error": f"{type(job.error).__name__}: {job.error}"} if job.error else {"ok": True, "maps": job.maps})
            else:
                self._saved, self._save_error = self._saved if job.error else time.monotonic(), repr(job.error) if job.error else ""
        if self._jobs:
            self._writer = threading.Thread(target=self._jobs[0].run, daemon=True)
            self._writer.start()

    def save(self, path: str) -> None:
        """Waits until the map has been written, for the end of the program."""
        self._write_all()
        job = self._store(path, request={})
        self._write_all()
        if job.error:
            raise job.error

    def _write_all(self) -> None:
        while self._jobs:
            self._write_next()
            if self._writer is not None:
                self._writer.join()

    def _request(self, q: dict) -> None:
        plan, what, answer = self.map.planner, q.get("do"), {"ok": True}
        try:
            if what in ("goto", "explore", "find", "forbid") and self.map.packet is None:
                raise ValueError("no scan has arrived yet")
            if what in ("goto", "forbid") and not self.map.joined and not q.get("here"):
                raise ValueError("the robot has not been recognised in the stored map yet, so its coordinates mean nothing; "
                                 "with --here they are those of the map that is shown now")
            if what in ("goto", "explore", "find") and (closed := self.map.waiting_areas) and not q.get("here"):
                raise ValueError(f"the robot would not keep out of {', '.join(closed)}: it has not been recognised in the stored map with these areas yet; "
                                 "with --here it goes all the same")
            if what == "goto":
                p, yaw = np.array([float(q["x"]), float(q["y"])]), None if q.get("yaw") is None else float(q["yaw"])
                if not np.isfinite([*p, yaw or 0.0]).all() or (np.linalg.norm(p - self.map.T_map_body()[:2, 3]) > self.map.FARTHEST and not self.map.grid.covers(p)):
                    raise ValueError(f"a goal has finite coordinates and is on the map or at most {self.map.FARTHEST:.0f} m away")
                if name := next((a.name for a in self.map.no_go.areas() if a.contains(p)), ""):
                    raise ValueError(f"this point is in the closed area {name}")
                answer["goal"] = plan.go_to(p, yaw, str(q.get("label", ""))).id
            elif what == "explore":
                answer["goal"] = plan.explore(str(q.get("label", ""))).id
            elif what == "find":
                self.map.find(str(q["phrase"]), time.monotonic())
            elif what in ("forbid", "allow"):
                if what == "allow":
                    self.map.allow(str(q["name"]))
                elif len(q["points"]) % 2:
                    raise ValueError("the points are pairs of coordinates: x y x y ...")
                else:
                    self.map.forbid(str(q["name"]), np.reshape(np.asarray(q["points"], float), (-1, 2)))
                self._next_save = 0.0                   # this must not get lost
                answer["no_go"] = [a.name for a in self.map.no_go.areas()]
            elif what == "cancel":
                if self._left is not None:              # the task of a dead process, not taken over yet
                    self._left = replace(self._left, goal=None, phrase="")
                self.map.cancel(time.monotonic())
            elif what == "save":
                if not Path(q["path"]).is_absolute():   # this process may run in another directory than the operator
                    raise ValueError("the directory has to be given with its whole path")
                self._store(q["path"], request=q)
                return                                  # `_write_next` will answer
            elif what == "status":
                answer.update(self.status())
            else:
                answer = {"ok": False, "error": f"unknown request {what!r}"}
        except (KeyError, TypeError, ValueError, OSError) as e:
            answer = {"ok": False, "error": f"{type(e).__name__}: {e}"}
        self.inbox.reply(q, answer)

    def status(self) -> dict:
        m = self.map
        pose = None if m.packet is None else [round(float(v), 3) for v in m.T_map_body()[:3, 3]]
        seen = {} if m.semantics is None else {"things": len(m.things), "pictures": m.semantics.pictures, "answers": m.semantics.answers}
        if self.detector is not None and hasattr(self.detector, "worker"):
            seen["detector"] = self.detector.worker.status()
        if m.search is not None:
            seen["search"] = {**m.search.status(), "log": m.search.log[-50:]}
        if m.monitor is not None:
            seen["cameras"] = m.monitor.status()
        if m.paths is not None:
            seen["path_model"] = m.paths.model.status()
        return {**seen, "scans": m.scan_count, "keyframes": len(m.backend.keyframes), "voxels": len(m.color), "colored": m.color.colored(1),
                "map_mb": round(m.nbytes / 1e6, 1), "localised": m.joined, "position": pose, "mode": m.report.mode, "safety": m.report.safety,
                "no_go": [{"name": a.name, "points": np.round(a.points, 2).tolist()} for a in m.no_go.areas()], "no_go_waiting": m.waiting_areas,
                "waiting_maps": len(m.stored), "autosave": {"age": None if self._saved is None else round(time.monotonic() - self._saved, 1), "error": self._save_error}
                if self.autosave else None,
                "route": 0 if m.planner.path is None else len(m.planner.path), "lost_scans": self.odom.channel.lost if self.odom.channel else 0,
                "backlog": self.odom.channel.backlog() if self.odom.channel else 0}

    def run(self, stop: threading.Event) -> None:
        while not stop.is_set():
            if not self.step():
                stop.wait(0.003)

    def close(self, failed: bool = False) -> None:
        """`failed`: by an error. Then the last guidance stays, so that the next process can take over task and map frame."""
        if self.view is not None:
            self.view.close()
        self._searcher.shutdown(wait=False, cancel_futures=True)
        if self.map.monitor is not None:
            self.map.monitor.close()
        if not failed:
            self._write_all()
        self.guidance.close(leave=failed)
        for c in (self.odom, self.report, *self.images.values(), self.inbox, *([self.detector] if hasattr(self.detector, "close") else []),
                  *([] if self.prediction is None else [self.map.paths.model, self.prediction])):
            c.close()
