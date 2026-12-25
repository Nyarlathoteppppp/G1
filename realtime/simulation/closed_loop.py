"""Deterministic closed-loop simulation of the complete stack.

Physics, sensors and the software under test share one simulated clock. Every message is delivered after
an explicit latency, so a run with the same seed gives the same result on any computer, and the effect of
latency can be studied instead of being an accident of the machine load. The software is the same
`RealtimeCore` that runs on live data.

Everything reported here is simulation. It says nothing about the real robot beyond the logic.
"""
from __future__ import annotations

import heapq
import itertools
import json
import tempfile
import time
from collections import deque
from dataclasses import dataclass, field

import numpy as np

from realtime import _core
from realtime.calibration.state import injection
from realtime.config import g1
from realtime.g1_adapter.dds_source import HostClock
from realtime.g1_adapter.motion import MotionGate, Permit
from realtime.geometry import inv, transform, wrap, yaw_of
from realtime.navigation.navigator import FOLLOW_MODEL, Mode
from realtime.runtime import contract
from realtime.runtime.core import CoreConfig, RealtimeCore
from realtime.runtime.front import FrontEnd
from realtime.runtime.map_server import MapServer
from realtime.runtime.messages import Guidance
from realtime.safety.supervisor import State
from realtime.sensors.camera_file import named_camera
from realtime.synchronization.clock import ClockEstimator

from .robot import G1Robot
from .sensors import ImuModel, Mid360, PoseHistory, SimCamera, SimDepth, mounted_off
from .world import World


@dataclass
class Latency:
    """Seconds, (mean, standard deviation). Defaults: Orin NX class estimates, to be replaced by measurements."""
    lidar_transport: tuple = (0.008, 0.002)
    perception: tuple = (0.040, 0.008)     # odometry + local map
    camera: tuple = (0.045, 0.010)         # exposure to application
    planning: tuple = (0.015, 0.004)       # local plan
    command: tuple = (0.045, 0.010)        # RPC and reaction of the walking controller
    model: tuple = (0.70, 0.03)            # learned local planner, M1 Pro measurement in fusion/results

    def draw(self, name: str, rng: np.random.Generator) -> float:
        m, s = getattr(self, name)
        return max(0.2 * m, float(rng.normal(m, s)))


FAULTS = {
    "lidar_loss": "no scans",
    "lidar_thin": "the share `value` of the points is missing, in blocks of 96 like lost packets",
    "imu_loss": "no IMU data",
    "state_loss": "neither joint angles nor any other state of the robot",
    "legs_stuck": "the joint angles stay as they were, while their stamps go on",
    "camera_loss": "no images",
    "depth_loss": "no pictures of the depth camera",
    "camera_clock": "the clock of the camera is off by `value` [s]; the stamps are converted like in `sensors/camera.py`",
    "slow_perception": "odometry and local map take `value` [s] longer",
    "plan_loss": "the local planner hangs",
    "control_restart": "the control half dies, a new one begins to work at the end",
    "lost_map": "the mapping half hangs",
    "map_restart": "the mapping half dies, a new one begins to work at the end with the map as it was stored `value` [s] before the start; a negative value: nothing was stored",
    "model_loss": "no answers of the learned local planner",
    "detector_loss": "no answers of the detector",
    "command_loss": "commands do not reach the robot",
    "adapter_restart": "the adapter dies, and with it all sensors of the robot and the way of the commands; a new one begins to work at the end",
    "takeover": "somebody uses the remote",
    "estop": "the emergency stop is pressed",
}


@dataclass
class Fault:
    """See FAULTS. Several of them may overlap."""
    kind: str
    start: float
    duration: float = 1.0
    value: float = 0.3

    def __post_init__(self):
        if self.kind not in FAULTS:
            raise ValueError(f"unknown fault {self.kind!r}")


@dataclass
class RunConfig:
    seed: int = 0
    max_time: float = 90.0
    latency: Latency = field(default_factory=Latency)
    camera: str = ""                       # "", "forward", "factory"
    camera_size: tuple = (320, 240)
    camera_rate: float = 5.0
    depth: bool = False                    # depth camera of the head, see `runtime.front.FrontEnd.on_depth`
    depth_rate: float = 15.0
    depth_off: tuple = (1.0, 0.01)         # its mounting differs from the drawing by angles and a height with these standard deviations [deg], [m]
    camera_error: tuple = ()               # (deg, cm, ms, from this time on [s]): mounting and clock differ from what the software believes
    camera_monitor: str = ""               # "watch" or "adopt", see runtime/camera_monitor.py
    plan_rate: float = 10.0
    guard_rate: float = 50.0
    background_rate: float = 5.0
    command_duration: float = 0.4          # robot-side watchdog of the velocity command
    auto_arm: float = 2.5                  # simulated operator arms the robot at this time
    rearm: bool = False                    # ... and again after every latched fault, and repeats the task if it was dropped
    patience: float = 15.0                 # so long the operator waits for the robot to be recognised in the map that was put aside
    legs: bool = True                      # joint angles are available for leg odometry
    self_hits: bool = False                # cast rays against the robot mesh too (slow)
    faults: tuple = ()
    explore: bool = False
    find: str = ""                         # name of a thing to go to; needs a camera and a detector
    tour: tuple = ()                       # points (x, y) of the world to walk to after the goal of the scene ...
    rest: float = 3.0                      # ... each after standing still for this long [s]
    progress: bool = False
    follow_model: float = FOLLOW_MODEL     # weight of the paths of the `predictor`, if there is one
    forbid: bool = False                   # the simulated operator closes `World.no_go` before the robot sets off


class ClosedLoop:
    def __init__(self, world: World, run: RunConfig | None = None, core: RealtimeCore | None = None, config: CoreConfig | None = None,
                 predictor=None, detector=None, T_true_map: np.ndarray | None = None):
        """`T_true_map`: where the frame of a stored map lies in the world, needed when `core` continues one."""
        self.world, self.run_cfg = world, run or RunConfig()
        r = self.run_cfg
        self.rng = np.random.default_rng(r.seed)
        self.robot = G1Robot(world)
        self.scene, self.walker_ids = world.scene()
        self.history = PoseHistory()
        self.lidar = Mid360(np.random.default_rng(r.seed + 1))
        self.imu = ImuModel(np.random.default_rng(r.seed + 2))
        self.joint_offset = np.random.default_rng(r.seed + 4).normal(0, 0.01, 12)  # zero-position errors [rad]
        self.core = core or RealtimeCore(config or g1.core_config())
        if predictor is not None:
            self.core.cfg.navigator.follow_model = r.follow_model
        self.camera = None
        if r.camera:
            self.camera = SimCamera(named_camera(r.camera, r.camera_size), np.random.default_rng(r.seed + 3))
        self.depth = None
        if r.depth:
            model, g = g1.depth_camera(), np.random.default_rng(r.seed + 5)
            self.depth = SimDepth(model, g, mounted_off(model.T_imu_cam, g, *r.depth_off))
        if r.camera_monitor:
            self.core.map.watch_cameras(r.camera_monitor == "adopt")
        self._tour = list(r.tour)
        self.predictor, self.detector = predictor, detector
        if detector is not None:
            self.core.map.look_with(detector.attach(self))
        without = {"model_loss": predictor, "detector_loss": detector, "camera_loss": self.camera, "camera_clock": self.camera, "depth_loss": self.depth}
        if missing := [f.kind for f in r.faults if without.get(f.kind, self) is None]:
            raise ValueError(f"nothing in this run can suffer from {', '.join(missing)}")
        self._queue: list = []
        self._order = itertools.count()
        self._imu_out: list = []
        self._unread: deque = deque(maxlen=contract.CAPACITY[contract.ODOM][0] - 1)      # for the mapping half; a SharedRing keeps one slot free
        self._left: Guidance | None = None     # by a mapping half that has died
        self._stored: tempfile.TemporaryDirectory | None = None
        self._state_t, self._legs = 0.0, self.robot.leg_angles()
        m, s = r.latency.camera                # stamps are exact as long as nothing is wrong with the clock
        self.adapter = MotionGate(Permit(True, True, "simulation"))      # the gate of the adapter; its clock knows the sensors already ...
        self._learning = HostClock().warmup    # ... but the one of a new adapter hands over nothing for so long [s]
        self._released: tuple = (None, None)   # last command of the safety gate and its header
        self._refusal: tuple = ()              # last status of the adapter: why it does not pass the commands on
        self._camera_clock = ClockEstimator(30.0, min_transport=max(0.2 * m, m - 3 * s)) if any(f.kind == "camera_clock" for f in r.faults) else None
        self.trace: list = []
        self.gate: list = []                   # every round of the safety gate: time, state, reasons, released command
        self.executed: list = []               # every change of the command that the robot follows: time, command
        self.odom: list = []
        self.timeline: list = []
        self.min_clearance = np.inf
        self.min_walker = np.inf
        self.T_true_odom: np.ndarray | None = None                   # of the first odometry frame
        self._truth = {} if T_true_map is None else {s.frame: T_true_map for s in self.core.map.stored}       # of the map frames, by name
        self._framed = np.inf                                        # when the newest of them has begun
        self._task_given = False
        self.search_config = None              # of `RunConfig.find`
        self._session = self.core.front.session
        self.path_length = 0.0
        self.wall = 0.0
        self.sim_errors: list = []

    # ---- event queue --------------------------------------------------------------------------
    def at(self, t: float, fn, *args) -> None:
        heapq.heappush(self._queue, (t, next(self._order), fn, args))

    def every(self, t: float, period: float, fn) -> None:
        def tick():
            fn()
            self.at(self.robot.t + period, tick)
        self.at(t, tick)

    def fault(self, *kinds: str) -> Fault | None:
        return next((f for f in self.run_cfg.faults if f.kind in kinds and f.start <= self.robot.t < f.start + f.duration), None)

    def cut(self, kind: str) -> bool:
        """Whether this stream between robot and software is interrupted, alone or with the adapter that carries all of them."""
        more = self._learning if kind in ("lidar_loss", "imu_loss") else 0.0
        return any(f.start <= self.robot.t < f.start + f.duration + (more if f.kind == "adapter_restart" else 0.0)
                   for f in self.run_cfg.faults if f.kind in (kind, "adapter_restart"))

    # ---- sensors ------------------------------------------------------------------------------
    def _lidar(self) -> None:
        t = self.robot.t
        if t < 0.15 or self.cut("lidar_loss"):
            return
        for k, i in enumerate(self.walker_ids):
            w = self.world.walkers[k]
            self.scene.move(i, np.array([*w.position(), w.height / 2], np.float32))
        scan = self.lidar.scan(self.scene, self.history, t, self._self_cast if self.run_cfg.self_hits else None)
        if thin := self.fault("lidar_thin"):
            block = (scan.rel_time * (self.lidar.points / self.lidar.period / 96)).astype(int)
            keep = self.rng.random(block.max() + 1)[block] >= thin.value
            scan.xyz, scan.rel_time = scan.xyz[keep], scan.rel_time[keep]
        l = self.run_cfg.latency
        delay = l.draw("lidar_transport", self.rng) + l.draw("perception", self.rng)
        slow = self.fault("slow_perception")
        self.at(t + delay + (slow.value if slow else 0.0), self._on_scan, scan)

    def _self_cast(self, origins: np.ndarray, dirs: np.ndarray) -> np.ndarray:
        """Range to the robot's own meshes. All rays use the pose and the origin of the last one, which is exact for
        parts that move with the head and good enough for the legs."""
        import mujoco

        m, d = self.robot.model, self.robot.data
        o = origins[-1].astype(float)
        n = len(dirs)
        gid, dist = np.full(n, -1, np.int32), np.full(n, -1.0)
        group = np.array([0, 1, 0, 0, 0, 0], np.uint8)
        mujoco.mj_multiRay(m, d, o, dirs.reshape(-1).astype(float), group, 0, -1, gid, dist, None, n, 2.0)
        out = np.where(dist > 0, dist, np.inf)
        names = np.array(["head" in m.mesh(m.geom_dataid[g]).name if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH else False for g in range(m.ngeom)])
        out[(gid >= 0) & names[np.maximum(gid, 0)]] = np.inf  # the sensors sit inside the head shell
        return out

    def _camera_tick(self) -> None:
        t = self.robot.t
        if t < 0.3 or self.fault("camera_loss"):
            return
        # Rows after the middle one are exposed later, so the image is rendered a moment afterwards.
        self.at(t + self.camera.model.readout_time / 2 + 0.003, self._expose, t)

    def _expose(self, t: float) -> None:
        image, _ = self.camera.capture(self.scene, self.history, t)
        step = self.fault("camera_clock")
        self.at(t + self.run_cfg.latency.draw("camera", self.rng), self._on_image, self.camera.stamp(t) + (step.value if step else 0.0), image)

    def _depth_tick(self) -> None:
        t = self.robot.t
        if t < 0.3 or self.fault("depth_loss"):
            return
        picture = self.depth.capture(self.scene, self.history, t, self._self_cast)
        self.at(t + self.run_cfg.latency.draw("camera", self.rng), self.core.on_depth, t, *picture)

    # ---- deliveries ---------------------------------------------------------------------------
    def _flush_imu(self) -> None:
        if self._imu_out:
            if not self.fault("control_restart"):
                self.core.on_imu(np.array(self._imu_out))
            self._imu_out.clear()

    def _on_scan(self, scan) -> None:
        self._flush_imu()
        if self.fault("control_restart"):
            return
        out, packet = self.core.front.on_scan(scan)
        if packet is not None:
            self._unread.append(packet)
            self._mapping()
        if out is None:
            return
        if out.lio.levelled and self.core.map.frame not in self._truth:
            T = self._true_pose(out.t) @ inv(np.asarray(out.lio.T_world_imu))
            self._truth[self.core.map.frame], self._framed = T @ inv(self.core.backend.T_map_odom), self.robot.t
            self.T_true_odom = T if self.T_true_odom is None else self.T_true_odom
        if self.T_true_odom is not None and not self._task_given and (self.core.map.joined or self.run_cfg.explore or self.run_cfg.find):
            self._task_given = True
            self._map_aligned()
        if out.lio.levelled and self.core.front.session == self._session:
            self.odom.append((out.t, np.asarray(out.lio.T_world_imu), self._true_pose(out.t), self.core.backend.T_map_odom.copy()))

    def _mapping(self) -> bool:
        """The mapping half reads its input. While it is silent the scans wait like in the ring between the two processes, which
        keeps the newest ones. A process that has been started anew reads what is written from then on."""
        if self.fault("map_restart"):
            self._unread.clear()
        if self.fault("map_restart", "lost_map"):
            return False
        while self._unread:
            p = self._unread.popleft()
            left, self._left = self._left, None
            if left is not None and left.session == p.session:
                self.core.map.resume(left, self.robot.t)
            self.core.map.on_packet(p)
        return True

    def _store_map(self) -> None:
        self._stored = tempfile.TemporaryDirectory(prefix="autosave_")
        self.core.map.storage(self._stored.name, everything=True)()

    def _new_map(self) -> None:
        """What a mapping process leaves behind is its last guidance and the last autosave."""
        c = self.core
        self._left = c.front.guidance
        c.map = MapServer.load(c.cfg, self._stored.name, c.lat, own=True) if self._stored else MapServer(c.cfg, recorder=c.lat)
        c.map.on_corrections = lambda k: c.apply_corrections(k)
        if self.detector is not None:
            c.map.look_with(self.detector)
        if self.run_cfg.camera_monitor:
            c.map.watch_cameras(self.run_cfg.camera_monitor == "adopt")

    def _new_control(self) -> None:
        """A control process leaves nothing behind. Its log stays for the report of the run."""
        c, log = self.core, self.core.safety.events
        c.front = FrontEnd(c.cfg, c.lat, session=self.robot.t)
        c.safety.events = log + [(round(self.robot.t, 3), "control half started anew")]

    def _new_adapter(self) -> None:
        self.adapter = MotionGate(self.adapter.permit)

    def _true_pose(self, t: float) -> np.ndarray:
        R, p = self.history.at(np.array([t]))
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = R[0], p[0]
        return T

    def _map_aligned(self) -> None:
        """The map frame is fixed now: hand over the task."""
        for name, points in self.world.no_go if self.run_cfg.forbid else ():
            if name not in [a.name for a in self.core.map.no_go.areas()]:
                self.core.map.forbid(name, [self.to_map(p) for p in points])
        if self.run_cfg.find:
            self.core.map.find(self.run_cfg.find, self.robot.t, self.search_config)
        elif self.run_cfg.explore:
            self.core.nav.explore(self.world.target)
        elif self.world.goal is not None:
            self.core.nav.go_to(self.to_map(self.world.goal[:2]), None if self.world.goal[2] is None else self.world.goal[2] - yaw_of(self.T_true_map))

    def to_map(self, xy) -> np.ndarray:
        return transform(inv(self.T_true_map), np.array([[xy[0], xy[1], 0.0]]))[0, :2]

    def to_world(self, xy) -> np.ndarray:
        return transform(self.T_true_map, np.array([[xy[0], xy[1], 0.0]]))[0, :2]

    def _on_image(self, t: float, image: np.ndarray) -> None:
        self._flush_imu()
        if self._camera_clock is not None:
            t = self._camera_clock.update(t, self.robot.t)
        if self._mapping():
            self.core.offer_image(0, self.camera.model, image, t)

    def _background(self) -> None:
        if self._mapping():
            self.core.background(self.robot.t)
            if self.core.map.monitor is not None:
                self.core.map.monitor.step()

    def _plan(self) -> None:
        self._flush_imu()
        out = None if self.fault("plan_loss", "control_restart") else self.core.plan(self.robot.t)
        if out is not None:
            self.at(self.robot.t + self.run_cfg.latency.draw("planning", self.rng), self.core.commit, out, self.robot.t)
            if not self.timeline or self.timeline[-1][1] != out.mode.value:
                self.timeline.append((round(self.robot.t, 2), out.mode.value))

    def _guard(self) -> None:
        self._flush_imu()
        if not self.fault("control_restart"):
            self._release()
        if not self.fault("adapter_restart"):
            self._forward()

    def _release(self) -> None:
        """One round of the safety gate in the control half."""
        t = self.robot.t
        if self.run_cfg.auto_arm and t >= self.run_cfg.auto_arm and self.core.safety.state is State.READY:
            self.core.safety.arm(t)
            self.run_cfg.auto_arm = 0.0
        elif self.run_cfg.rearm and not self.run_cfg.auto_arm and self.core.safety.state in (State.LATCHED, State.READY):
            seen = self.core.map.joined or t - self._framed > self.run_cfg.patience          # in the end he shows the goal in the new map
            if seen and self.core.safety.arm(t) and self.core.nav.goal is None:
                self._map_aligned()
        s = self.core.guard(t, estop=self.fault("estop") is not None, remote_active=self.fault("takeover") is not None, robot_state_age=t - self._state_t,
                            executed=not self._refusal, refusal=self._refusal)
        self.gate.append((t, s.state.value, s.reasons, *s.command))
        self._released = s.command.copy(), {"t": t, "state": s.state.value}

    def _forward(self) -> None:
        """One round of the adapter, which has a gate of its own."""
        t = self.robot.t
        robot = contract.RobotState(self._state_t, 500, remote_t=t, remote_active=self.fault("takeover") is not None, estop=self.fault("estop") is not None)
        decision = self.adapter.evaluate(t, *self._released, robot)
        self._refusal = tuple(decision.reasons)
        if not self.fault("command_loss"):
            self.at(t + self.run_cfg.latency.draw("command", self.rng), self._execute, decision.velocity, t)

    def _execute(self, command: np.ndarray, sent: float) -> None:
        self._obey(command)
        self._last_command = self.robot.t

    def _obey(self, command: np.ndarray) -> None:
        if np.any(command != self.robot.command):
            self.executed.append((self.robot.t, *command))
        self.robot.command = command

    # ---- main loop ----------------------------------------------------------------------------
    def run(self) -> dict:
        r = self.run_cfg
        start = time.perf_counter()
        self._last_command = 0.0
        self.every(0.2, self.lidar.period, self._lidar)
        self.every(0.25, 1 / r.background_rate, self._background)
        self.every(0.31, 1 / r.plan_rate, self._plan)
        self.every(0.3, 1 / r.guard_rate, self._guard)
        if self.camera is not None:
            self.every(0.33, 1 / r.camera_rate, self._camera_tick)
        if self.depth is not None:
            self.every(0.34, 1 / r.depth_rate, self._depth_tick)
        if r.camera_error:
            self.at(r.camera_error[3], lambda: self.camera.move(injection(*r.camera_error[:3])))
        if self.predictor is not None:
            self.every(1.0, self.predictor.period, lambda: self.predictor.tick(self))
        for f in r.faults:
            if f.kind == "map_restart" and f.value >= 0:
                self.at(f.start - f.value, self._store_map)
            if new := {"map_restart": self._new_map, "control_restart": self._new_control, "adapter_restart": self._new_adapter}.get(f.kind):
                self.at(f.start, new)
        imu_sum, n = np.zeros(6), 0
        last = self.robot.pose()[:2]
        end_after = None
        while self.robot.t < r.max_time:
            self.robot.step()
            t = self.robot.t
            self.history.add(t, *self.robot.imu_pose())
            imu_sum += self.robot.imu_reading()
            n += 1
            if n == 2:
                if not self.cut("imu_loss"):
                    self._imu_out.append([t - self.robot.dt / 2 + self.core.cfg.imu_delay, *self.imu.measure(imu_sum / 2)])  # stamped late, like the real one
                imu_sum[:] = 0
                n = 0
            if self.robot._n % 4 == 0 and not self.cut("state_loss"):
                self._state_t = t
                if not self.fault("legs_stuck"):
                    self._legs = self.robot.leg_angles()
                if r.legs:
                    self.core.on_feet(t, g1.feet_in_imu(self._legs + self.joint_offset))
            if t - self._last_command > r.command_duration:
                self._obey(np.zeros(3))      # robot-side watchdog
            while self._queue and self._queue[0][0] <= t + 1e-9:
                _, _, fn, args = heapq.heappop(self._queue)
                fn(*args)
            if self.robot._n % 40 == 0:
                p = self.robot.pose()
                self.path_length += float(np.linalg.norm(p[:2] - last))
                last = p[:2]
                self.min_clearance = min(self.min_clearance, self.world.clearance(p))
                for w in self.world.walkers:
                    self.min_walker = min(self.min_walker, float(np.linalg.norm(w.position() - p[:2])) - w.radius)
                nav, saf = self.core.last_nav, self.core.last_safety
                self.trace.append((t, *p, *self.robot.velocity(), *self.robot.command, nav.speed_limit if nav else 0.0,
                                   nav.time_to_collision if nav else 0.0, nav.observation_age if nav else 0.0))
                if self.robot.fallen:
                    break
                if end_after is None and (self.search.done if self.search is not None else not r.find and self.core.nav.mode in (Mode.ARRIVED, Mode.FAILED)):
                    end_after = t + (r.rest if self._tour else 1.0)
                if end_after is not None and t > end_after:
                    if not self._tour:
                        break
                    self.world.goal, end_after = (*self._tour.pop(0), None), None
                    self._map_aligned()
                if r.progress and self.robot._n % 4000 == 0:
                    print(f"  t={t:5.1f} pos=({p[0]:.2f},{p[1]:.2f}) mode={self.core.nav.mode.value} safety={self.core.safety.state.value}"
                          f" cmd={np.round(self.robot.command, 2)} {saf.reasons if saf else ''}", flush=True)
        self.wall = time.perf_counter() - start
        return self.report()

    search = property(lambda self: self.core.map.search)

    @property
    def T_true_map(self) -> np.ndarray | None:
        """Where the frame of the running map lies in the world. It becomes the frame of the stored map when both are joined."""
        return self._truth.get(self.core.map.frame)

    # ---- evaluation ---------------------------------------------------------------------------
    def odometry_error(self) -> dict:
        if len(self.odom) < 2:
            return {}
        e, a = [], []
        for _, T, G, _ in self.odom:
            D = inv(G) @ self.T_true_odom @ T
            e.append(np.linalg.norm((self.T_true_odom @ T)[:3, 3] - G[:3, 3]))
            a.append(np.arccos(np.clip((np.trace(D[:3, :3]) - 1) / 2, -1, 1)))
        e, a = np.array(e), np.degrees(a)
        return {"rmse_cm": round(float(np.sqrt((e ** 2).mean()) * 100), 2), "sigma_final_cm": round(self.core.last_scan.lio.position_sigma * 100, 1), "max_cm": round(float(e.max() * 100), 2),
                "final_cm": round(float(e[-1] * 100), 2), "rot_rmse_deg": round(float(np.sqrt((a ** 2).mean())), 3),
                "disputed_scans": self.core.lat.events("odometry_disputed"), "conflict_scans": self.core.lat.events("odometry_conflict")}

    def map_error(self) -> float | None:
        """Error of the position in the map at the end [cm]."""
        p, b = self.core.map.packet, self.core.backend
        if p is None or self.T_true_map is None:
            return None
        return round(float(np.linalg.norm((self.T_true_map @ b.T_map_odom @ p.T_odom_imu)[:3, 3] - self._true_pose(p.t)[:3, 3])) * 100, 1)

    def report(self) -> dict:
        p = self.robot.pose()
        goal = self.world.goal
        d = float(np.linalg.norm(p[:2] - np.asarray(goal[:2], float))) if goal is not None else None
        mode = self.core.nav.mode
        tr = np.array(self.trace) if self.trace else np.zeros((1, 13))
        ages = tr[tr[:, 12] > 0, 12]
        ok = mode is Mode.ARRIVED and not self.robot.fallen and not self.robot.collisions and (d is None or self.run_cfg.explore or d < 0.6)
        found = {}
        if self.search is not None:
            s, items = self.search, [i for i in self.world.items if i.label == self.world.target]
            at = None if s.target is None else transform(self.T_true_map, s.target.position[None])[0]
            miss = None if at is None or not items else min(float(np.linalg.norm(at - np.asarray(i.center))) for i in items)
            gap = min((float(np.linalg.norm(p[:2] - np.asarray(i.center[:2]))) for i in items), default=None)
            ok = s.state.value == "found" and miss is not None and miss < 0.5 and not self.robot.fallen and not self.robot.collisions
            found = {"search": s.status() | {"error_m": None if miss is None else round(miss, 3), "robot_to_thing_m": None if gap is None else round(gap, 2),
                                             "duration_s": None if s.ended is None else round(s.ended - s.started, 1), "log": s.log}}
        if self.core.map.monitor is not None:
            found["cameras"] = self.core.map.monitor.status()
        return found | {
            "scene": self.world.name, "seed": self.run_cfg.seed, "success": bool(ok), "mode": mode.value, "safety": self.core.safety.state.value,
            "time_s": round(self.robot.t, 1), "path_m": round(self.path_length, 2), "goal_distance_m": None if d is None else round(d, 3),
            "collisions": self.robot.contacts[:6], "fallen": self.robot.fallen,
            "min_clearance_m": round(float(self.min_clearance), 3), "min_pedestrian_gap_m": None if np.isinf(self.min_walker) else round(self.min_walker, 3),
            "mean_speed": round(self.path_length / max(self.robot.t - 3.0, 1e-3), 3),
            "observation_age_ms_p50_p95": [round(float(v) * 1e3) for v in np.percentile(ages, [50, 95])] if len(ages) else None,
            "odometry": self.odometry_error(), "map_error_cm": self.map_error(), "core": self.core.status(), "timeline": self.timeline[:20],
            "safety_events": self.core.safety.events[:20], "wall_s": round(self.wall, 1),
        }


def main() -> None:
    import argparse

    from .world import SCENES

    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("scene", choices=sorted(SCENES))
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--max-time", type=float, default=90.0)
    ap.add_argument("--camera", default="", choices=["", "forward", "factory"])
    ap.add_argument("--depth", action="store_true", help="depth camera that sees the floor in front of the feet")
    ap.add_argument("--camera-error", type=float, nargs=4, default=(), metavar=("DEG", "CM", "MS", "FROM"),
                    help="from this time on the camera sits and stamps otherwise than the software believes")
    ap.add_argument("--camera-monitor", default="", choices=["", "watch", "adopt"], help="look for such an error, and correct it")
    ap.add_argument("--start", type=float, nargs=3, metavar=("X", "Y", "YAW"), help="other start pose than the one of the scene")
    ap.add_argument("--tour", type=float, nargs=2, action="append", default=[], metavar=("X", "Y"), help="walk on to this point after the goal, can be repeated")
    ap.add_argument("--explore", action="store_true")
    ap.add_argument("--forbid", action="store_true", help="the simulated operator closes what no sensor shows: the glass in the scene `glass`")
    ap.add_argument("--self-hits", action="store_true")
    ap.add_argument("--no-legs", action="store_true", help="no leg odometry")
    ap.add_argument("--fault", action="append", default=[], metavar="KIND:START:DURATION[:VALUE]", help="; ".join(f"{k}: {v}" for k, v in FAULTS.items()))
    ap.add_argument("--rearm", action="store_true", help="the simulated operator arms again after latched faults")
    ap.add_argument("--save", default=None, help="write trace and maps for plotting (.npz)")
    ap.add_argument("--quiet", action="store_true")
    a = ap.parse_args()
    faults = tuple(Fault(p[0], *map(float, p[1:])) for p in (f.split(":") for f in a.fault))
    world = SCENES[a.scene]()
    world.start = tuple(a.start or world.start)
    sim = ClosedLoop(world, RunConfig(a.seed, a.max_time, camera=a.camera, camera_error=tuple(a.camera_error), camera_monitor=a.camera_monitor, depth=a.depth,
                                      explore=a.explore, tour=tuple(map(tuple, a.tour)), self_hits=a.self_hits, legs=not a.no_legs, faults=faults, rearm=a.rearm, forbid=a.forbid,
                                      progress=not a.quiet))
    rep = sim.run()
    print(json.dumps(rep, ensure_ascii=False, default=str))
    print(sim.core.lat.table())
    if a.save:
        g = sim.core.grid
        np.savez_compressed(a.save, trace=np.array(sim.trace), grid=g.state, grid_origin=g.origin, grid_cell=g.cell, local=sim.core.local.state,
                            esdf=sim.core.local.esdf, local_origin=np.asarray(sim.core.local.grid_origin), T_true_map=sim.T_true_map,
                            T_map_odom=sim.core.backend.T_map_odom, path=sim.core.nav._path if sim.core.nav._path is not None else np.zeros((0, 2)))


if __name__ == "__main__":
    main()
