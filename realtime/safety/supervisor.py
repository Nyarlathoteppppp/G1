"""Last gate between the planner and the robot.

The supervisor does not trust the planner, the map or any learned model. It looks at ages, at health flags
and at the newest raw scan, and it can only reduce a command. Its only automatic action is zero velocity:
damping makes a standing humanoid fall, so it stays a human decision.

Faults are either transient (the command is zero while they last) or latched (an operator has to re-arm).
"""
from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum

import numpy as np


class State(str, Enum):
    INIT = "init"            # waiting for healthy inputs
    READY = "ready"          # healthy, not armed: commands are computed and logged only
    ACTIVE = "active"        # commands pass
    HOLD = "hold"            # transient fault, zero velocity
    LATCHED = "latched"      # needs an operator


@dataclass
class SafetyConfig:
    max_vx: float = 0.6
    max_vy: float = 0.3
    max_wz: float = 0.7
    acc_v: float = 0.8                    # slew limit when speeding up [m/s^2]
    acc_w: float = 2.0
    lidar_timeout: float = 0.30           # [s]
    imu_timeout: float = 0.10
    command_timeout: float = 0.30
    robot_state_timeout: float = 0.20
    recover_time: float = 0.5             # inputs must be healthy for this long before HOLD ends
    lost_time: float = 1.0                # localisation unhealthy for this long latches
    min_match_ratio: float = 0.35         # share of LiDAR points explained by the map
    max_position_sigma: float = 0.8       # drift the filter admits to within the life of the local map: stop [m]
    degraded_position_sigma: float = 0.35  # walk slowly from here on: obstacles are still seen, the way to the goal is not certain [m]
    degraded_speed: float = 0.3
    max_tilt: float = 0.45                # [rad]
    max_body_rate: float = 2.5            # [rad/s], mean over the time below: a foot that hits the ground turns the head faster than
    rate_window: float = 0.1              # this for up to 20 ms, but the mean stayed below 1.5 in all recordings of a real G1 [s]
    # Protective field on the raw scan.
    front: float = 0.39                   # body extent ahead of the pelvis; forearms and hands reach furthest [m]
    rear: float = 0.24
    side: float = 0.25
    side_margin: float = 0.05             # beside the body, on the way
    margin: float = 0.12                  # ahead of the body, after the stop
    min_speed: float = 0.12               # rather stand than walk slower than this [m/s]
    reaction: float = 0.35
    decel: float = 0.8
    min_height: float = 0.10              # above the ground [m]
    max_height: float = 1.45
    min_points: int = 4
    # Command tracking: a stuck robot or a dead interface.
    tracking_time: float = 1.5            # latch after so long; a refusal by the adapter may last as long
    tracking_command: float = 0.2         # slower movements prove nothing [m/s]
    tracking_ratio: float = 0.2           # a robot that follows does more than this share of what it is told to
    tracking_lever: float = 0.5           # a turn counts with the speed at this distance from the axis [m]
    tracking_lag: float = 0.4             # time that a robot may take to follow [s]
    tracking_window: float = 0.5          # of the running means: marching on the spot sways the body by 0.1 m/s, twice a second [s]


# What the adapter waits for a new release by the operator for, and what this gate calls it.
ADAPTER_LATCHES = {"start_latched": "adapter_restarted", "takeover_latched": "manual_takeover", "estop_latched": "estop"}


@dataclass
class SafetyInput:
    now: float
    lidar_age: float
    imu_age: float
    command: np.ndarray
    command_age: float
    match_ratio: float = 1.0
    position_sigma: float = 0.0
    localisation_ok: bool = True
    motion_conflict: bool = False          # LiDAR and legs disagree on how the robot moves, and nobody knows who is right
    no_go: bool = False                    # the robot stands in an area that an operator has closed
    tilt: float = 0.0
    body_rate: float = 0.0
    velocity: np.ndarray = field(default_factory=lambda: np.zeros(3))      # measured, body frame
    points_body: np.ndarray | None = None  # newest scan, levelled body frame, z above ground
    points_age: float = 0.0
    robot_state_age: float = 0.0
    remote_active: bool = False            # the operator touches the remote
    estop: bool = False
    controller_ready: bool = True          # walking mode of the robot
    executed: bool = True                  # False: the adapter passes nothing on, for one reason or another
    refusal: tuple[str, ...] = ()          # its reasons, unless it has never been permitted to move the robot (shadow mode)


@dataclass
class SafetyOutput:
    command: np.ndarray
    state: State
    reasons: tuple[str, ...] = ()
    stop_distance: float = 0.0
    free_distance: float = float("inf")


class SafetySupervisor:
    def __init__(self, config: SafetyConfig | None = None):
        self.cfg = config or SafetyConfig()
        self.state = State.INIT
        self.latched: set[str] = set()
        self._armed = False
        self._healthy_since: float | None = None
        self._lost_since: float | None = None
        self._refused_since: float | None = None
        self._tracking = Tracking(self.cfg)
        self._last = np.zeros(3)
        self._t: float | None = None
        self.events: list[tuple[float, str]] = []

    # ---- operator -----------------------------------------------------------------------------
    def arm(self, now: float) -> bool:
        """Explicit operator action. Only possible while everything is healthy; clears latched faults."""
        if self._healthy_since is None or now - self._healthy_since < self.cfg.recover_time:
            return False
        self.latched.clear()
        self._armed, self._refused_since = True, None
        self._log(now, "armed")
        return True

    def disarm(self, now: float) -> None:
        self._armed = False
        self._log(now, "disarmed")

    def _log(self, now: float, text: str) -> None:
        self.events.append((round(now, 3), text))
        del self.events[:-500]

    # ---- cycle --------------------------------------------------------------------------------
    def step(self, x: SafetyInput) -> SafetyOutput:
        c = self.cfg
        dt = 0.02 if self._t is None else float(np.clip(x.now - self._t, 0.0, 0.2))
        self._t = x.now
        fault: list[str] = []
        latch: list[str] = []
        if x.estop:
            latch.append("estop")
        if x.remote_active:
            latch.append("manual_takeover")
        if x.robot_state_age > c.robot_state_timeout:
            (latch if x.robot_state_age > 5 * c.robot_state_timeout else fault).append("robot_state_lost")
        if x.tilt > c.max_tilt or x.body_rate > c.max_body_rate:
            latch.append("tilt")
        if not np.isfinite(x.lidar_age) or x.lidar_age > c.lidar_timeout:
            fault.append("lidar_timeout")
        if not np.isfinite(x.imu_age) or x.imu_age > c.imu_timeout:
            fault.append("imu_timeout")
        if not x.controller_ready:
            fault.append("controller_not_walking")
        if x.motion_conflict:
            fault.append("motion_conflict")    # both agree again once the robot stands
        if x.no_go:
            fault.append("no_go_area")         # nobody knows which way out is free: an operator leads it out with the remote
        lost = not x.localisation_ok or x.match_ratio < c.min_match_ratio or x.position_sigma > c.max_position_sigma
        if lost:
            self._lost_since = x.now if self._lost_since is None else self._lost_since
            (latch if x.now - self._lost_since > c.lost_time else fault).append("localisation")
        else:
            self._lost_since = None

        if self._armed:     # the adapter waits for the operator, who has to learn of it
            latch += [why for r, why in ADAPTER_LATCHES.items() if r in x.refusal and why not in latch]

        healthy = not fault and not latch
        self._healthy_since = (x.now if self._healthy_since is None else self._healthy_since) if healthy else None
        if self._armed:  # faults only latch while the robot is under our control
            for r in latch:
                if r not in self.latched:
                    self.latched.add(r)
                    self._log(x.now, "latched " + r)
            if self.latched:
                self._armed = False

        before = self.state
        settled = healthy and x.now - self._healthy_since >= c.recover_time
        if self.latched:
            self.state = State.LATCHED
        elif not self._armed:
            self.state = State.READY if settled else State.INIT
        elif not healthy or (before is State.HOLD and not settled):
            self.state = State.HOLD
        else:
            self.state = State.ACTIVE
        if self.state is not before:
            self._log(x.now, f"{before.value} -> {self.state.value}" + (f" ({', '.join(fault + latch)})" if fault or latch else ""))

        reasons = list(dict.fromkeys(fault + latch + sorted(self.latched)))
        cmd = np.asarray(x.command, float).copy()
        if self.state in (State.HOLD, State.LATCHED, State.INIT):
            self._last, self._refused_since = np.zeros(3), None
            self._tracking.reset()
            return SafetyOutput(np.zeros(3), self.state, tuple(reasons))
        if x.command_age > c.command_timeout or not np.isfinite(cmd).all():
            reasons.append("command_stale" if np.isfinite(cmd).all() else "command_invalid")
            cmd = np.zeros(3)
        cmd = np.clip(cmd, [-0.5 * c.max_vx, -c.max_vy, -c.max_wz], [c.max_vx, c.max_vy, c.max_wz])
        if x.position_sigma > c.degraded_position_sigma:
            cmd[:2] *= min(1.0, c.degraded_speed / max(1e-6, float(np.hypot(cmd[0], cmd[1]))))
            reasons.append("localisation_degraded")

        # Protective field: distance to the first raw return in the corridor swept by the command.
        speed = float(np.hypot(cmd[0], cmd[1]))
        measured = float(np.hypot(*np.asarray(x.velocity[:2], float)))
        v = max(speed, measured)
        stop = v * (x.points_age + c.reaction) + v * v / (2 * c.decel) + c.margin
        free = float("inf")
        if x.points_body is not None and speed > 1e-3:
            free = self.free_distance(x.points_body, cmd)
            if free < stop:
                # When the way is blocked, one of the two components may still lead away from what blocks it. Taking that
                # one as well would leave a robot that steps on the spot next to a wall at the mercy of its drift.
                options = [self._allowed(cmd[:2], free, x.points_age)]
                if min(abs(cmd[0]), abs(cmd[1])) > 0.01:
                    for part in (np.array([cmd[0], 0.0]), np.array([0.0, cmd[1]])):
                        options.append(self._allowed(part, self.free_distance(x.points_body, np.array([*part, cmd[2]])), x.points_age))
                best = max(options, key=lambda o: float(o @ cmd[:2]))
                cmd[:2] = best
                reasons.append("protective_slow" if best.any() else "protective_stop")
        if x.points_body is not None and abs(cmd[2]) > 0.05 and speed < 0.1 and self.turn_blocked(x.points_body, float(cmd[2])):
            cmd[2] = 0.0
            reasons.append("turn_blocked")

        # Slew limit for speeding up. Slowing down is never delayed.
        for k, a in ((0, c.acc_v), (1, c.acc_v), (2, c.acc_w)):
            prev = self._last[k]
            if abs(cmd[k]) > abs(prev) or cmd[k] * prev < 0:
                cmd[k] = prev + float(np.clip(cmd[k] - prev, -a * dt, a * dt)) if cmd[k] * prev >= 0 else float(np.clip(cmd[k], -a * dt, a * dt))
        self._last = cmd.copy()

        if self.state is State.ACTIVE and (why := self._ignored(x, cmd, dt)):
            self.latched.add(why)
            self._armed = False
            self._log(x.now, "latched " + why)
            self.state, self._last = State.LATCHED, np.zeros(3)
            return SafetyOutput(np.zeros(3), self.state, (why,))
        return SafetyOutput(cmd, self.state, tuple(dict.fromkeys(reasons)), stop, free)

    def _allowed(self, v: np.ndarray, free: float, age: float) -> np.ndarray:
        """The velocity, slowed down so that the robot can still stop within `free`."""
        c = self.cfg
        speed, t = float(np.hypot(*v)), age + c.reaction
        vmax = c.decel * (np.sqrt(t * t + 2 * max(0.0, free - c.margin) / c.decel) - t) if np.isfinite(free) else np.inf
        return v * 0.0 if vmax < min(c.min_speed, speed) else v * min(1.0, vmax / max(speed, 1e-6))

    def free_distance(self, pts: np.ndarray, cmd: np.ndarray) -> float:
        """How far the body box can move along the command before the first raw return gets into it."""
        c = self.cfg
        speed = float(np.hypot(cmd[0], cmd[1]))
        ux, uy = cmd[0] / speed, cmd[1] / speed
        m = (pts[:, 2] > c.min_height) & (pts[:, 2] < c.max_height) & (np.abs(pts[:, 0]) < 4.0) & (np.abs(pts[:, 1]) < 4.0)
        x, y = pts[m, 0], pts[m, 1]
        # Straighten the arc of the command, so that a corner is not mistaken for an obstacle ahead.
        k = float(np.clip(cmd[2] / max(speed, 0.15), -1.5, 1.5))
        bend = 0.5 * k * np.square(np.clip(x * ux + y * uy, 0, 1.2))
        x, y = x + uy * bend, y - ux * bend

        def beside(d: np.ndarray, within: np.ndarray, extent: float, outward: float) -> float:
            """Extent of one side with its margin. The margin counts for motion along that side; it shrinks to what there is
            already, because passing a wall is allowed while approaching it is not."""
            d = d[within & (d > 0)]
            near = np.partition(d, c.min_points - 1)[c.min_points - 1] if len(d) >= c.min_points else np.inf
            return float(np.clip(near - 0.02, extent - 0.03, extent + c.side_margin * (1 - max(0.0, outward))))

        in_x, in_y = (x > -c.rear) & (x < c.front), np.abs(y) < c.side
        front, rear = beside(x, in_y, c.front, ux), beside(-x, in_y, c.rear, -ux)
        left, right = beside(y, in_x, c.side, uy), beside(-y, in_x, c.side, -uy)
        # Interval of travel during which each point is inside the moving box.
        enter, leave = np.zeros(len(x)), np.full(len(x), np.inf)
        for q, u, lo, hi in ((x, ux, -rear, front), (y, uy, -right, left)):
            if abs(u) < 1e-3:
                leave[(q <= lo) | (q >= hi)] = -1.0
                continue
            a, b = (q - hi) / u, (q - lo) / u
            enter, leave = np.maximum(enter, np.minimum(a, b)), np.minimum(leave, np.maximum(a, b))
        d = enter[(leave > enter) & ~((x * ux + y * uy) < 0.1)]       # what is level with the body or behind it is not in the way
        return float(np.partition(d, c.min_points - 1)[c.min_points - 1]) if len(d) >= c.min_points else float("inf")

    def turn_blocked(self, pts: np.ndarray, wz: float) -> bool:
        """Whether half a second of turning on the spot would swing the hands into something."""
        c = self.cfg
        m = (pts[:, 2] > c.min_height) & (pts[:, 2] < c.max_height) & (np.abs(pts[:, 0]) < 0.6) & (np.abs(pts[:, 1]) < 0.6)
        p = pts[m, :2]

        def inside(q):
            return (q[:, 0] < c.front) & (q[:, 0] > -c.rear) & (np.abs(q[:, 1]) < c.side)

        s, k = np.sin(0.5 * wz), np.cos(0.5 * wz)
        return int((inside(p @ np.array([[k, -s], [s, k]])) & ~inside(p)).sum()) >= c.min_points

    def _ignored(self, x: SafetyInput, cmd: np.ndarray, dt: float) -> str:
        """Why the commands have had no effect for too long, if so."""
        self._refused_since = None if not x.refusal else x.now if self._refused_since is None else self._refused_since
        if self._refused_since is not None and x.now - self._refused_since > self.cfg.tracking_time:
            return "commands_refused"
        if not x.executed:
            self._tracking.reset()
            return ""
        return "not_following_commands" if self._tracking.step(dt, cmd, x.velocity) > self.cfg.tracking_time else ""


class Tracking:
    """For how long the robot has not done what it was told to.

    Running means are compared, not samples: a robot that marches on the spot sways, and a planner among people changes its mind
    several times a second. While the commands ask for little, the time stands still.
    """

    def __init__(self, config: SafetyConfig):
        self.cfg = config
        self.reset()

    def reset(self) -> None:
        self.time = 0.0
        self._expected, self._asked, self._seen = np.zeros(3), np.zeros(3), np.zeros(3)

    def step(self, dt: float, command: np.ndarray, velocity: np.ndarray) -> float:
        c = self.cfg
        lever, a = np.array([1.0, 1.0, c.tracking_lever]), min(1.0, dt / c.tracking_window)
        self._expected += min(1.0, dt / c.tracking_lag) * (lever * command - self._expected)
        self._asked += a * (self._expected - self._asked)
        self._seen += a * (lever * np.asarray(velocity[:3], float) - self._seen)
        speed = float(np.linalg.norm(self._asked))
        if speed > c.tracking_command:
            self.time = 0.0 if float(self._seen @ self._asked) >= c.tracking_ratio * speed * speed else self.time + dt
        return self.time
