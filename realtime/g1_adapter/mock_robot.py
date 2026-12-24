"""A stand-in for the G1 on a private DDS domain: same topics, types, units and stamps, plus the `sport` service.

    python -I -m realtime.g1_adapter.mock_robot --body sim --scene office --seconds 60

Simulation only. What the firmware does when `duration` expires, how it treats commands outside the walking
state and how fast it answers is not public; the behaviour here is an assumption written down in code.
"""
from __future__ import annotations

import argparse
import json
import os
import signal
import threading
import time
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from . import dds
from . import messages as M


@dataclass
class Fault:
    """kind:start:duration[:value]. Kinds: rpc_delay (value seconds), rpc_drop, sensor_loss, low_state_loss, takeover,
    estop, remote_off, fsm (value = state)."""
    kind: str
    start: float
    duration: float
    value: float = 0.0

    @classmethod
    def parse(cls, text: str) -> "Fault":
        kind, *v = text.split(":")
        return cls(kind, *map(float, v))


class KinematicBody:
    """Unicycle with a first-order velocity response in an empty 10 x 8 m room. Needs numpy only."""

    dt = 0.005
    half = np.array([5.0, 4.0])
    height = 1.23                       # LiDAR above the floor [m]
    ceiling = 2.7

    def __init__(self, seed: int = 0):
        self.rng = np.random.default_rng(seed)
        self.command, self.v, self.p = np.zeros(3), np.zeros(3), np.zeros(3)     # p: x, y, yaw
        self.t = 0.0
        self._acc = np.zeros(2)

    def step(self) -> None:
        dv = (self.command - self.v) * min(1.0, self.dt / 0.25)
        self.v += dv
        self._acc = dv[:2] / self.dt
        c, s = np.cos(self.p[2]), np.sin(self.p[2])
        self.p += np.array([c * self.v[0] - s * self.v[1], s * self.v[0] + c * self.v[1], self.v[2]]) * self.dt
        self.p[:2] = np.clip(self.p[:2], -self.half + 0.4, self.half - 0.4)
        self.t += self.dt

    def imu(self) -> np.ndarray:
        """Sensor frame: upside down, i.e. y and z of the body frame are flipped."""
        f = np.array([self._acc[0], self._acc[1], M.GRAVITY + 1.5 * np.sin(2 * np.pi * 2.5 * self.t)])
        v = np.array([0, 0, -self.v[2], f[0], -f[1], -f[2]])
        return v + self.rng.normal(0, [0.003] * 3 + [0.03] * 3)

    def scan(self, t_end: float, points: int = 20000) -> tuple[np.ndarray, np.ndarray]:
        rel = (np.arange(points) + 0.5) * 0.1 / points
        az = self.rng.uniform(0, 2 * np.pi, points)
        el = np.radians(self.rng.uniform(-7, 52, points))
        d = np.column_stack([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)])
        yaw = self.p[2] + self.v[2] * (rel - 0.1)
        c, s = np.cos(yaw), np.sin(yaw)
        w = np.column_stack([c * d[:, 0] + s * d[:, 1], s * d[:, 0] - c * d[:, 1], -d[:, 2]])    # sensor to world
        o = np.array([*self.p[:2], self.height])
        hi = np.array([*self.half, self.ceiling])
        lo = np.array([*-self.half, 0.0])
        with np.errstate(divide="ignore"):
            r = np.where(w > 0, (hi - o) / w, (lo - o) / w).min(1)
        return d * r[:, None], rel

    def low_state(self) -> tuple[list, list, np.ndarray]:
        y = self.p[2] / 2
        return [np.cos(y), 0.0, 0.0, np.sin(y)], [0.0, 0.0, self.v[2]], np.zeros(12)

    def pose(self) -> np.ndarray:
        return self.p.copy()

    def outcome(self) -> dict:
        return {}


class SimBody:
    """Walking robot, scenes, LiDAR and IMU models of realtime/simulation. Needs mujoco and the compiled core."""

    dt = 0.005

    def __init__(self, scene: str = "office", seed: int = 0):
        from realtime.simulation.robot import G1Robot
        from realtime.simulation.sensors import ImuModel, Mid360, PoseHistory
        from realtime.simulation.world import SCENES

        self.world = SCENES[scene]()
        self.robot = G1Robot(self.world)
        self.scene, self.walkers = self.world.scene()
        self.lidar, self.model = Mid360(np.random.default_rng(seed + 1)), ImuModel(np.random.default_rng(seed + 2))
        self.history, self._history_type = PoseHistory(), PoseHistory
        self._lock = threading.Lock()
        self._imu = np.zeros(6)

    @property
    def t(self) -> float:
        return self.robot.t

    @property
    def command(self) -> np.ndarray:
        return self.robot.command

    @command.setter
    def command(self, v) -> None:
        self.robot.command = np.array(v, float)

    def step(self) -> None:
        acc = np.zeros(6)
        for _ in range(2):
            self.robot.step()
            acc += self.robot.imu_reading() / 2
            with self._lock:
                self.history.add(self.robot.t, *self.robot.imu_pose())
        self._imu = self.model.measure(acc)

    def imu(self) -> np.ndarray:
        return self._imu

    def scan(self, t_end: float) -> tuple[np.ndarray, np.ndarray]:
        h = self._history_type()
        with self._lock:                # the physics thread keeps appending
            h._t, h._p, h._q = self.history._t.copy(), self.history._p.copy(), self.history._q.copy()
        for i, w in zip(self.walkers, self.world.walkers):
            self.scene.move(i, np.array([*w.position(), w.height / 2], np.float32))
        s = self.lidar.scan(self.scene, h, t_end)
        return s.xyz, s.rel_time

    def low_state(self) -> tuple[list, list, np.ndarray]:
        d = self.robot.data
        return d.qpos[3:7].tolist(), d.qvel[3:6].tolist(), d.qpos[self.robot._qa]

    def pose(self) -> np.ndarray:
        return self.robot.pose()

    def outcome(self) -> dict:
        return {"collisions": self.robot.contacts[:6], "fallen": bool(self.robot.fallen)}


class MockRobot:
    """Publishes with the pace of the wall clock. `clock_offset` separates sensor stamps from the host clock."""

    def __init__(self, domain: int, iface: str, body, faults=(), clock_offset: float = 1.7e9, drift: float = 2e-5,
                 imu_lag: float = 0.0087, fsm: int = 500):
        if domain == 0:
            raise SystemExit("domain 0 is the real robot, the mock refuses to join it")
        dds.require_cyclonedds()
        from unitree_sdk2py.core.channel import ChannelFactoryInitialize
        from unitree_sdk2py.idl.default import unitree_hg_msg_dds__BmsState_, unitree_hg_msg_dds__LowState_

        ChannelFactoryInitialize(domain, iface)
        self.body, self.faults = body, list(faults)
        self.clock_offset, self.drift, self.imu_lag = clock_offset, drift, imu_lag
        self.participant = dds.Participant(domain, iface, configure=False)
        w = self.participant.writer
        self._imu, self._cloud, self._low = w(dds.IMU), w(dds.CLOUD), w(dds.LOW_STATE)
        self._sport, self._bms = w(dds.SPORT_STATE), w(dds.BATTERY)
        self._low_msg, self._bms_msg = unitree_hg_msg_dds__LowState_(), unitree_hg_msg_dds__BmsState_()
        self._low_msg.mode_machine, self._bms_msg.soc = 5, 80
        self.fsm = fsm
        self.velocity, self.until = np.zeros(3), 0.0
        self.received: list = []        # monotonic arrival, velocity, duration
        self.published: dict[str, list] = {"imu": [], "scan": []}    # sensor stamp, monotonic time of publication
        self.trace: list = []           # t, pose, applied command
        self.start = time.monotonic()
        self._stop = threading.Event()
        self._scan_due = threading.Event()
        self._scan_t = 0.0
        self.service = self._make_service()

    def fault(self, kind: str) -> Fault | None:
        t = time.monotonic() - self.start
        return next((f for f in self.faults if f.kind == kind and f.start <= t < f.start + f.duration), None)

    # ---- sport service, official server class ---------------------------------------------------
    def _make_service(self):
        from unitree_sdk2py.g1.loco import g1_loco_api as api
        from unitree_sdk2py.rpc.server import Server

        robot = self

        class Sport(Server):
            def Init(self):
                self._SetApiVersion(api.LOCO_API_VERSION)
                self._RegistHandler(api.ROBOT_API_ID_LOCO_GET_FSM_ID, lambda p: (0, json.dumps({"data": robot.current_fsm()})), False)
                self._RegistHandler(api.ROBOT_API_ID_LOCO_SET_VELOCITY, robot._set_velocity, False)

            def _SendResponse(self, response):
                if not robot.fault("rpc_drop"):
                    super()._SendResponse(response)

        s = Sport(api.LOCO_SERVICE_NAME)
        s.Init()
        s.Start(False)
        return s

    def current_fsm(self) -> int:
        f = self.fault("fsm")
        return int(f.value) if f else self.fsm

    def _set_velocity(self, parameter: str):
        if self.fault("rpc_drop"):
            return 0, ""
        f = self.fault("rpc_delay")
        if f:
            time.sleep(f.value)
        q = json.loads(parameter)
        now = time.monotonic()
        self.received.append((now, *q["velocity"], q["duration"]))
        self.velocity, self.until = np.array(q["velocity"], float), now + q["duration"]
        return 0, ""                    # also outside the walking states, as reported for real firmware

    # ---- publishing -----------------------------------------------------------------------------
    def stamp(self, t: float) -> float:
        return (self.start + t) * (1 + self.drift) + self.clock_offset

    def _scan_loop(self) -> None:
        while not self._stop.is_set():
            if not self._scan_due.wait(0.2):
                continue
            self._scan_due.clear()
            t = self._scan_t
            xyz, rel = self.body.scan(t)
            p = np.zeros(len(xyz) + 200, M.FACTORY_POINT)      # missing returns are (0, 0, 0)
            p["x"][200:], p["y"][200:], p["z"][200:] = xyz.T
            p["time"][200:] = rel * 1e9
            p["ring"] = np.arange(len(p)) % 4
            data = M.encode_cloud(self.stamp(t - 0.1), p)
            if not self.fault("sensor_loss"):
                self.published["scan"].append((self.stamp(t - 0.1), time.monotonic()))
                dds.write_raw(self._cloud, data)

    def _publish_low(self) -> None:
        if self.fault("low_state_loss"):
            return
        m = self._low_msg
        quat, gyro, legs = self.body.low_state()
        m.tick = round(self.body.t * 1000)
        m.imu_state.quaternion, m.imu_state.gyroscope = [float(v) for v in quat], [float(v) for v in gyro]
        m.imu_state.accelerometer = [0.0, 0.0, M.GRAVITY]
        for i, v in enumerate(legs):
            m.motor_state[i].q = float(v)
        if self.fault("remote_off"):
            raw = bytes(40)
        elif self.fault("estop"):
            raw = M.encode_remote(buttons=("L2", "B"))
        elif self.fault("takeover"):
            raw = M.encode_remote(ly=0.5)
        else:
            raw = M.encode_remote()
        m.wireless_remote = list(raw)
        self._low.write(m)

    def run(self, seconds: float, stop: threading.Event | None = None) -> dict:
        sport_type = dds.types()[dds.SPORT_STATE]
        scans = threading.Thread(target=self._scan_loop, daemon=True)
        scans.start()
        self.start = time.monotonic()
        n, late = 0, 0.0
        b = self.body
        while (now := time.monotonic()) < self.start + seconds and not (stop and stop.is_set()):
            if self.start + b.t + b.dt > now:
                time.sleep(max(0.0005, self.start + b.t + b.dt - now))
                continue
            late = max(late, now - self.start - b.t - b.dt)
            walking = self.current_fsm() in (500, 501, 801)
            b.command = self.velocity if walking and now < self.until else np.zeros(3)
            b.step()
            n += 1
            if not self.fault("sensor_loss"):
                v, stamp = b.imu(), self.stamp(b.t + self.imu_lag)
                self.published["imu"].append((stamp, time.monotonic()))
                dds.write_raw(self._imu, M.encode_imu(stamp, v[:3], v[3:] / M.GRAVITY))
            if n % 4 == 0:
                self._publish_low()
            if n % 10 == 0:
                self._sport.write(sport_type(self.current_fsm(), 0, 0, 0.0))
                self.trace.append((time.monotonic(), *b.pose().tolist(), *np.asarray(b.command).tolist()))
            if n % 200 == 0:
                self._bms.write(self._bms_msg)
            if n % 20 == 0 and b.t > 0.2:
                self._scan_t = b.t
                self._scan_due.set()
        self._stop.set()
        scans.join(2.0)
        return {"start": self.start, "clock_offset": self.clock_offset, "drift": self.drift, "imu_lag": self.imu_lag, "late_ms_max": 1e3 * late,
                "received": self.received, "published": self.published, "trace": self.trace, **self.body.outcome()}


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--domain", type=int, default=1)
    p.add_argument("--iface", default="lo")
    p.add_argument("--body", choices=("kinematic", "sim"), default="kinematic")
    p.add_argument("--scene", default="office")
    p.add_argument("--seconds", type=float, default=30.0)
    p.add_argument("--fsm", type=int, default=500)
    p.add_argument("--fault", type=Fault.parse, action="append", default=[], help=Fault.__doc__)
    p.add_argument("--report", type=Path, help="write everything received and published to this JSON file")
    a = p.parse_args(argv)
    body = SimBody(a.scene) if a.body == "sim" else KinematicBody()
    robot = MockRobot(a.domain, a.iface, body, a.fault, fsm=a.fsm)
    stop = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.set())
    print("mock robot ready", flush=True)
    report = robot.run(a.seconds, stop)
    if a.report:
        a.report.write_text(json.dumps(report))
    print(json.dumps({"imu": len(report["published"]["imu"]), "scan": len(report["published"]["scan"]), "commands": len(report["received"]),
                      "late_ms_max": round(report["late_ms_max"], 1), "pose": np.round(body.pose(), 3).tolist()}), flush=True)
    os._exit(0)                         # the SDK server threads are not daemons


if __name__ == "__main__":
    raise SystemExit(main())
