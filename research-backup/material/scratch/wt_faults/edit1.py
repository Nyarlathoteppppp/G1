import re, sys
p = "/home/user/wt/faults/realtime/simulation/closed_loop.py"
s = open(p).read()

def sub(old, new, count=1):
    global s
    assert s.count(old) == count, (s.count(old), old)
    s = s.replace(old, new)

sub('''import heapq
import itertools
import json
import time
from dataclasses import asdict, dataclass, field
''', '''import heapq
import itertools
import json
import tempfile
import time
from collections import deque
from dataclasses import dataclass, field
''')
sub('''from realtime.navigation.navigator import Mode
from realtime.runtime.core import CoreConfig, RealtimeCore
from realtime.safety.supervisor import State
''', '''from realtime.navigation.navigator import Mode
from realtime.runtime import contract
from realtime.runtime.core import CoreConfig, RealtimeCore
from realtime.runtime.front import FrontEnd
from realtime.runtime.map_server import MapServer
from realtime.runtime.messages import Guidance
from realtime.safety.supervisor import State
''')
sub('''@dataclass
class Fault:
    """kind: lidar_loss, imu_loss, camera_loss, model_loss, command_loss, slow_perception, takeover, estop, lost_map"""
    kind: str
    start: float
    duration: float = 1.0
    value: float = 0.3
''', '''FAULTS = {
    "lidar_loss": "no scans",
    "lidar_thin": "the share `value` of the points is missing, in blocks of 96 like lost packets",
    "imu_loss": "no IMU data",
    "state_loss": "neither joint angles nor any other state of the robot",
    "legs_stuck": "the joint angles stay as they were, while their stamps go on",
    "camera_loss": "no images",
    "camera_clock": "the stamps of the images are off by `value` [s]",
    "slow_perception": "odometry and local map take `value` [s] longer",
    "plan_loss": "the local planner hangs",
    "control_restart": "the control half dies, a new one begins to work at the end",
    "lost_map": "the mapping half hangs",
    "map_restart": "the mapping half dies, a new one begins to work at the end with the map as it was stored `value` [s] before the start; a negative value: nothing was stored",
    "model_loss": "no answers of the learned local planner",
    "detector_loss": "no answers of the detector",
    "command_loss": "commands do not reach the robot",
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
''')
sub('''        self.predictor, self.detector = predictor, detector
        if detector is not None:
            self.core.map.look_with(detector.attach(self))
''', '''        self.predictor, self.detector = predictor, detector
        if detector is not None:
            self.core.map.look_with(detector.attach(self))
        without = {"model_loss": predictor, "detector_loss": detector, "camera_loss": self.camera, "camera_clock": self.camera}
        if missing := [f.kind for f in r.faults if without.get(f.kind, self) is None]:
            raise ValueError(f"nothing in this run can suffer from {', '.join(missing)}")
''')
sub('''        self._imu_out: list = []
        self.trace: list = []
''', '''        self._imu_out: list = []
        self._unread: deque = deque(maxlen=contract.CAPACITY[contract.ODOM][0] - 1)      # for the mapping half; a SharedRing keeps one slot free
        self._left: Guidance | None = None     # by a mapping half that has died
        self._stored: tempfile.TemporaryDirectory | None = None
        self._state_t, self._legs = 0.0, self.robot.leg_angles()
        self.trace: list = []
        self.gate: list = []                   # every round of the safety gate: time, state, reasons, released command
        self.executed: list = []               # every change of the command that the robot follows: time, command
''')
sub('''    def fault(self, kind: str, t: float | None = None) -> Fault | None:
        t = self.robot.t if t is None else t
        return next((f for f in self.run_cfg.faults if f.kind == kind and f.start <= t < f.start + f.duration), None)
''', '''    def fault(self, *kinds: str) -> Fault | None:
        return next((f for f in self.run_cfg.faults if f.kind in kinds and f.start <= self.robot.t < f.start + f.duration), None)
''')
sub('''        scan = self.lidar.scan(self.scene, self.history, t, self._self_cast if self.run_cfg.self_hits else None)
''', '''        scan = self.lidar.scan(self.scene, self.history, t, self._self_cast if self.run_cfg.self_hits else None)
        if thin := self.fault("lidar_thin"):
            block = (scan.rel_time * (self.lidar.points / self.lidar.period / 96)).astype(int)
            keep = self.rng.random(block.max() + 1)[block] >= thin.value
            scan.xyz, scan.rel_time = scan.xyz[keep], scan.rel_time[keep]
''')
sub('''        self.at(t + self.run_cfg.latency.draw("camera", self.rng), self._on_image, t, image)
''', '''        step = self.fault("camera_clock")
        self.at(t + self.run_cfg.latency.draw("camera", self.rng), self._on_image, t + (step.value if step else 0.0), image)
''')
sub('''    # ---- deliveries ---------------------------------------------------------------------------
    def _flush_imu(self) -> None:
        if self._imu_out:
            self.core.on_imu(np.array(self._imu_out))
            self._imu_out.clear()

    def _on_scan(self, scan) -> None:
        self._flush_imu()
        out = self.core.on_scan(scan)
        if out is None:
            return
''', '''    # ---- deliveries ---------------------------------------------------------------------------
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
''')
sub('''    def _true_pose(self, t: float) -> np.ndarray:
''', '''    def _mapping(self) -> bool:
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
        self.core.map.save(self._stored.name)

    def _new_map(self) -> None:
        """What a mapping process leaves behind is its last guidance and the last autosave."""
        c = self.core
        self._left = c.front.guidance
        c.map = MapServer.load(c.cfg, self._stored.name, c.lat) if self._stored else MapServer(c.cfg, recorder=c.lat)
        c.map.on_corrections = lambda k: c.apply_corrections(k)
        if self.detector is not None:
            c.map.look_with(self.detector)

    def _new_control(self) -> None:
        """A control process leaves nothing behind. Its log stays for the report of the run."""
        c, log = self.core, self.core.safety.events
        c.front = FrontEnd(c.cfg, c.lat, session=self.robot.t)
        c.safety.events = log + [(round(self.robot.t, 3), "control half started anew")]

    def _true_pose(self, t: float) -> np.ndarray:
''')
sub('''    def _on_image(self, t: float, image: np.ndarray) -> None:
        self._flush_imu()
        self.core.offer_image(0, self.camera.model, image, t)

    def _background(self) -> None:
        self.core.background(self.robot.t)

    def _plan(self) -> None:
        self._flush_imu()
        out = self.core.plan(self.robot.t)
''', '''    def _on_image(self, t: float, image: np.ndarray) -> None:
        self._flush_imu()
        if self._mapping():
            self.core.offer_image(0, self.camera.model, image, t)

    def _background(self) -> None:
        if self._mapping():
            self.core.background(self.robot.t)

    def _plan(self) -> None:
        self._flush_imu()
        out = None if self.fault("plan_loss", "control_restart") else self.core.plan(self.robot.t)
''')
sub('''    def _guard(self) -> None:
        self._flush_imu()
        t = self.robot.t
''', '''    def _guard(self) -> None:
        self._flush_imu()
        if self.fault("control_restart"):
            return
        t = self.robot.t
''')
sub('''        s = self.core.guard(t, estop=self.fault("estop") is not None, remote_active=self.fault("takeover") is not None)
''', '''        s = self.core.guard(t, estop=self.fault("estop") is not None, remote_active=self.fault("takeover") is not None, robot_state_age=t - self._state_t)
        self.gate.append((t, s.state.value, s.reasons, *s.command))
''')
sub('''    def _execute(self, command: np.ndarray, sent: float) -> None:
        self.robot.command = command
        self._last_command = self.robot.t
''', '''    def _execute(self, command: np.ndarray, sent: float) -> None:
        self._obey(command)
        self._last_command = self.robot.t

    def _obey(self, command: np.ndarray) -> None:
        if np.any(command != self.robot.command):
            self.executed.append((self.robot.t, *command))
        self.robot.command = command
''')
sub('''        if self.predictor is not None:
            self.every(1.0, self.predictor.period, lambda: self.predictor.tick(self))
''', '''        if self.predictor is not None:
            self.every(1.0, self.predictor.period, lambda: self.predictor.tick(self))
        for f in r.faults:
            if f.kind == "map_restart" and f.value >= 0:
                self.at(f.start - f.value, self._store_map)
            if f.kind in ("map_restart", "control_restart"):
                self.at(f.start, self._new_map if f.kind == "map_restart" else self._new_control)
''')
sub('''            if r.legs and self.robot._n % 4 == 0:
                self.core.on_feet(t, g1.feet_in_imu(self.robot.leg_angles() + self.joint_offset))
            if t - self._last_command > r.command_duration:
                self.robot.command = np.zeros(3)  # robot-side watchdog
''', '''            if self.robot._n % 4 == 0 and not self.fault("state_loss"):
                self._state_t = t
                if not self.fault("legs_stuck"):
                    self._legs = self.robot.leg_angles()
                if r.legs:
                    self.core.on_feet(t, g1.feet_in_imu(self._legs + self.joint_offset))
            if t - self._last_command > r.command_duration:
                self._obey(np.zeros(3))      # robot-side watchdog
''')
sub('''                if end_after is None and (self.search.done if self.search is not None else self.core.nav.mode in (Mode.ARRIVED, Mode.FAILED)):
''', '''                if end_after is None and (self.search is not None and self.search.done if r.find or self.search is not None else self.core.nav.mode in (Mode.ARRIVED, Mode.FAILED)):
''')
sub('''    ap.add_argument("--fault", action="append", default=[], metavar="KIND:START:DURATION[:VALUE]")
''', '''    ap.add_argument("--fault", action="append", default=[], metavar="KIND:START:DURATION[:VALUE]", help="; ".join(f"{k}: {v}" for k, v in FAULTS.items()))
''')
open(p, "w").write(s)
