"""Control half of the system: odometry, local map, local planner and safety gate.

Everything the robot needs in order not to run into something is in this file and runs in one process. It keeps
working when the mapping process, a model or the network is slow, stuck or dead: the route then simply gets old.

Up to three threads may use one `FrontEnd`: one calls `on_scan`, one calls `plan`, one calls `on_imu`, `on_feet` and
`guard`. They meet in `snapshot`, which is replaced as a whole after every scan and never modified.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass

import numpy as np

from realtime import _core
from realtime.geometry import inv, levelled, transform, yaw_of
from realtime.localization.leg_odometry import LegOdometry
from realtime.mapping.near_field import NearField
from realtime.mapping.no_go import Fence
from realtime.navigation.navigator import LocalNavigator, NavOutput
from realtime.navigation.reanchor import StampedPath
from realtime.safety.supervisor import SafetyInput, SafetyOutput, SafetySupervisor, State

from .config import CoreConfig
from .latency import LatencyRecorder
from .messages import Guidance, LocalView, Report, ScanPacket


@dataclass
class ScanOutput:
    t: float
    lio: _core.LioResult
    local: _core.LocalMapStats | None
    keyframe: object | None = None


@dataclass(frozen=True)
class Snapshot:
    """What planning and the safety gate know about the world: the result of one scan."""
    t: float
    lio: _core.LioResult
    drift_sigma: float
    ground_offset: float
    points_level: np.ndarray             # of all sensors, levelled axes, IMU origin
    local: LocalView


class FrontEnd:
    def __init__(self, config: CoreConfig, recorder: LatencyRecorder | None = None, session: float = 0.0):
        self.cfg = config
        self.lat = recorder or LatencyRecorder()
        self.safety = SafetySupervisor(self.cfg.safety)
        self.legs = LegOdometry(self.cfg.legs)
        self.near = NearField(self.cfg.near)           # its correction belongs to the camera, not to one odometry frame
        self.T_imu_body = inv(self.cfg.T_body_imu)
        self._turns = np.zeros((1, 4))                # time and angular rate of the last IMU samples
        self.last_imu = -np.inf
        self.index = 0
        self.last_nav_time = -np.inf
        self.last_safety: SafetyOutput | None = None
        self.free = True                              # False: the gate is closed or nobody carries out what it releases
        self._begin(session)

    def _begin(self, session: float) -> None:
        """Starts an odometry frame. The mapping half notices the new session and looks for it in its map; until then there is
        no route, and an operator has to arm the robot again."""
        self.session = session                        # start time of the odometry, identifies its frame
        self.snapshot: Snapshot | None = None         # None until the vertical is known
        self.last_scan: ScanOutput | None = None
        self.last_nav: NavOutput | None = None
        self.prediction: StampedPath | None = None
        self.guidance: Guidance | None = None         # newest answer of the mapping half, applied by `plan`
        self.fence = Fence([], np.eye(4))             # what an operator has closed
        self.lio = _core.Lio(self.cfg.lio)
        self.local = _core.LocalMap(self.cfg.local_map)
        self.nav = LocalNavigator(self.cfg.navigator)
        self._sigma: deque = deque()                  # (time, position variance), to tell drift from an old, constant error
        self._ground_offset: float | None = None      # ground height relative to the IMU, world vertical
        self._started = self._usable = None           # times of the first scan and of the last one that gave a pose
        self._sent = -np.inf

    # ---- sensors ------------------------------------------------------------------------------
    def on_imu(self, rows: np.ndarray) -> None:
        """rows: (N, 7) time [s], angular rate [rad/s], specific force [m/s^2], LiDAR IMU frame."""
        if len(rows):
            if self.cfg.imu_delay:
                rows = np.column_stack([rows[:, 0] - self.cfg.imu_delay, rows[:, 1:]])
            self.lio.add_imu_batch(rows)
            self.last_imu = float(rows[-1, 0])
            q = np.concatenate([self._turns, rows[:, :4]])
            self._turns = q[q[:, 0] > self.last_imu - self.cfg.safety.rate_window]

    def on_feet(self, t: float, feet_imu: np.ndarray, velocity: np.ndarray | None = None) -> None:
        """Positions of both soles in the IMU frame, IMU time. Optional: without them blank corridors end in a stop."""
        s = self.last_scan
        if s is None or not s.lio.ok:
            return
        self.legs.push(t, feet_imu, velocity, self._turns[-1, 1:] - np.asarray(s.lio.gyro_bias), np.asarray(s.lio.T_world_imu)[2, :3])

    def on_waist(self, T_body_imu: np.ndarray) -> None:
        """The LiDAR turns with the torso while commands refer to the pelvis: call it with every state of the joints."""
        self.T_imu_body = inv(T_body_imu)

    def on_depth(self, t: float, points_imu: np.ndarray, lens_imu: np.ndarray) -> None:
        """Points of a picture taken at time t by a depth camera that sees the floor in front of the feet. Optional."""
        self.near.offer(t, points_imu, lens_imu)

    def scan_problem(self, scan) -> str | None:
        """Why a scan cannot be used. A driver that reports point times in other units fails here, not in the map."""
        span = scan.t_end - scan.t0
        if not np.isfinite(span) or not 0.0 < span <= self.cfg.max_scan_time:
            return "duration"
        if len(scan.xyz) < self.cfg.min_scan_points:
            return "too_few_points"
        lo, hi = float(np.min(scan.rel_time)), float(np.max(scan.rel_time))
        if not (-1e-3 <= lo and hi <= span + 1e-3) or len(scan.xyz) > self.cfg.max_point_rate * (hi - lo):
            return "point_times"
        if self.last_scan is not None and scan.t_end <= self.last_scan.t:
            return "not_newer"
        return None

    def on_scan(self, scan) -> tuple[ScanOutput | None, ScanPacket | None]:
        """Registers a scan and updates the local map. The first value is None for a scan that cannot be used, which is
        counted; the second one is the message for the mapping half, None as long as the vertical is not known."""
        problem = self.scan_problem(scan)
        if problem is not None:
            self.lat.count("scan_" + problem)
            return None, None
        leg = self.legs.velocity(scan.t_end + self.cfg.lio.lidar_time_offset)
        if leg is not None:
            self.lio.add_velocity(*leg)
        with self.lat.span("lio"):
            r = self.lio.process(scan.t0, scan.t_end, scan.xyz, scan.rel_time)
        out = ScanOutput(r.t, r, None)
        if self._started is None:
            self._started = self._usable = r.t
        if r.t - self._usable > self.cfg.max_blind:   # it may be anywhere by now, the prediction is worth nothing
            self.lat.count("odometry_restarted")
            self._begin(self.session + r.t - self._started)
            return out, None
        if r.ok and not r.distorted and not r.rejected:
            self._usable = r.t
        if not r.ok or not r.levelled or r.distorted:  # nothing that belongs into a map
            self.last_scan = out
            return out, None
        self.index += 1
        T = np.asarray(r.T_world_imu)
        pts_imu = self.lio.last_points_imu()
        pts = transform(T, pts_imu)
        level = pts - T[:3, 3].astype(np.float32)
        if self._ground_offset is None:
            self._ground_offset = self._first_ground(level)
            foot = self._foot(T)
            self.local.assume_free(foot[0], foot[1], 1.0, foot[2])
        with self.lat.span("near_field"):
            near = self.near.points(r.t, self.lio.pose_at, inv(self.T_imu_body), self.local)
        with self.lat.span("local_map"):
            out.local = self.local.update(r.t, pts, T[:3, 3] + T[:3, :3] @ self._lidar_origin, self._foot(T), *(near or ()))
            view = LocalView.of(r.t, self.local)
        if near is not None:
            level = np.vstack([level, near[0][self.local.near_index] - T[:3, 3].astype(np.float32)])
        self._track_ground(T, view)
        self._sigma.append((r.t, r.position_sigma ** 2))
        while r.t - self._sigma[0][0] > self.cfg.drift_window:
            self._sigma.popleft()
        if r.imu_gap > self.cfg.max_imu_gap:
            self.lat.count("imu_gap")
        if r.disputed:
            self.lat.count("odometry_conflict" if r.conflict else "odometry_disputed")
        self.last_scan = out
        self.snapshot = Snapshot(r.t, r, self.drift_sigma, self._ground_offset, level, view)
        track = self.lio.history_after(max(self._sent, r.t - 1.0))
        self._sent = r.t
        # A robot that is lost would only spoil the map with what it writes now.
        trusted = self.drift_sigma <= self.cfg.safety.max_position_sigma and not r.conflict
        return out, ScanPacket(r.t, self.session, self.index, T, track, pts_imu, self.local.dynamic_index, self.local.take_cleared(),
                               r.position_sigma, trusted, self._ground_offset, self.T_imu_body, view)

    @property
    def drift_sigma(self) -> float:
        """Growth of the position uncertainty over the last seconds [m]. Zero while LiDAR sees every direction."""
        return float(np.sqrt(max(0.0, self._sigma[-1][1] - min(v for _, v in self._sigma)))) if self._sigma else np.inf

    @property
    def _lidar_origin(self) -> np.ndarray:
        return np.asarray(self.cfg.lio.T_imu_lidar)[:3, 3]

    def _first_ground(self, lev: np.ndarray) -> float:
        near = lev[np.linalg.norm(lev[:, :2], axis=1) < 3.0]
        near = near[np.abs(near[:, 2] + self.cfg.sensor_height) < 0.5]
        if len(near) < 30:
            return -self.cfg.sensor_height
        h, e = np.histogram(near[:, 2], bins=np.arange(-self.cfg.sensor_height - 0.5, -self.cfg.sensor_height + 0.5, 0.02))
        k = int(np.argmax(np.convolve(h, np.ones(3), "same")))
        m = np.abs(near[:, 2] - (e[k] + 0.01)) < 0.04
        return float(np.median(near[m, 2]))

    def _foot(self, T: np.ndarray) -> np.ndarray:
        p = (T @ self.T_imu_body)[:3, 3]
        return np.array([p[0], p[1], T[2, 3] + self._ground_offset])

    def _track_ground(self, T: np.ndarray, local: LocalView) -> None:
        """Follows the ground the robot stands on, so that crouching or ramps do not break the height logic."""
        g, s, c = local.ground, local.state, local.config.cell
        x, y = np.floor((self._foot(T)[:2] - local.grid_origin) / c).astype(int)
        r = int(0.35 / c)
        w = np.s_[max(0, y - r):y + r + 1, max(0, x - r):x + r + 1]
        h = g[w][s[w] == 1]
        if len(h) > 10:
            d = float(np.median(h)) - T[2, 3] - self._ground_offset
            self._ground_offset += float(np.clip(d, -0.03, 0.03)) * 0.5

    # ---- poses --------------------------------------------------------------------------------
    def body_pose(self, t: float) -> tuple[np.ndarray, np.ndarray, float] | None:
        """Levelled body pose in the odometry frame, planar velocity in the body frame (vx vy wz) and pose age."""
        s = self.lio.state_at(t)
        return None if s is None else self._levelled(s)

    def _levelled(self, state) -> tuple[np.ndarray, np.ndarray, float]:
        T_wi, v_w, w_i, age = state
        L = levelled(T_wi, self.T_imu_body, -self.cfg.sensor_height if self.snapshot is None else self.snapshot.ground_offset)
        w_w = T_wi[:3, :3] @ w_i
        v = v_w + np.cross(w_w, T_wi[:3, :3] @ self.T_imu_body[:3, 3])
        vb = L[:3, :3].T @ v
        return L, np.array([vb[0], vb[1], w_w[2]]), age

    # ---- control ------------------------------------------------------------------------------
    def plan(self, now: float) -> NavOutput | None:
        """Local plan for a command that takes effect at now + control_latency. Runs at 10-20 Hz."""
        s, g = self.snapshot, self.guidance
        if s is None:
            return None
        if g is not None and g is not self.nav.guidance and g.session == self.session:
            self.accept(g)
        te = now + self.cfg.control_latency
        p = self.body_pose(te)
        if p is None:
            return None
        T, v, _ = p
        with self.lat.span("local_plan"):
            out = self.nav.step(now, self.fence.on(s.local), T, v, te - s.t, self.prediction, None if self.last_safety is None else self.last_safety.command, self.free)
        if self.prediction is not None and out.prior is not None:
            self.lat.count("model_" + out.prior.reason)
        return out

    def accept(self, g: Guidance) -> None:
        """News from the mapping half. When it falls silent, the last ones hold."""
        self.nav.accept(g)
        self.fence = Fence(g.no_go, inv(g.T_map_odom))

    def commit(self, nav: NavOutput, planned_at: float) -> None:
        """Hands a finished plan to the safety gate. Kept apart from `plan` because planning takes time."""
        self.last_nav, self.last_nav_time = nav, planned_at

    def guard(self, now: float, **external) -> SafetyOutput:
        """Safety gate, runs at the command rate. `external`: remote_active, estop, robot_state_age, ..."""
        with self.lat.span("safety"):
            scan, s, nav = self.last_scan, self.snapshot, self.last_nav
            x = SafetyInput(
                now=now, lidar_age=np.inf if scan is None else now - scan.t, imu_age=now - self.last_imu,
                command=np.zeros(3) if nav is None else nav.command, command_age=np.inf if nav is None else now - self.last_nav_time,
                match_ratio=0.0, position_sigma=np.inf, localisation_ok=False, **external)   # not localised until shown otherwise
            state = self.lio.state_at(now)
            if s is not None and state is not None and scan is not None and scan.lio.levelled:
                r, p = scan.lio, self._levelled(state)
                x.localisation_ok = bool(r.ok and not r.distorted and r.imu_gap <= self.cfg.max_imu_gap)
                x.motion_conflict = bool(r.conflict)
                x.match_ratio, x.position_sigma = r.matched / max(1, r.points_match), s.drift_sigma
                T_wi = state[0]
                up = T_wi[2, :3] @ self.T_imu_body[:3, 2]
                x.tilt = float(np.arccos(np.clip(up, -1, 1)))
                x.body_rate = float(np.linalg.norm((T_wi[:3, :3] @ self._turns[:, 1:].mean(0))[:2]))
                x.velocity = p[1]
                x.points_body, x.points_age, x.no_go = self._points_now(s, p[0]), now - s.t, bool(self.fence.inside(p[0][:2, 3]))
                if len(posts := self.fence.points(p[0])):
                    x.points_body = np.concatenate([x.points_body, posts])
            self.last_safety = self.safety.step(x)
            self.free = self.last_safety.state is State.ACTIVE and x.executed
        return self.last_safety

    @staticmethod
    def _points_now(s: Snapshot, T_odom_body: np.ndarray) -> np.ndarray:
        """Raw points of the newest scan as seen from where the robot is now, z above the ground."""
        q = s.points_level
        d = q[:, :2] + (np.asarray(s.lio.T_world_imu)[:2, 3] - T_odom_body[:2, 3]).astype(np.float32)
        yaw = yaw_of(T_odom_body)
        c, n = np.float32(np.cos(yaw)), np.float32(np.sin(yaw))
        return np.column_stack([c * d[:, 0] + n * d[:, 1], -n * d[:, 0] + c * d[:, 1], q[:, 2] - np.float32(s.ground_offset)])

    def report(self, now: float) -> Report:
        n, s = self.last_nav, self.last_safety
        r = Report(now, self.nav.goal.id if self.nav.goal else 0, self.nav.mode.value, self.nav.replan, self.nav.give_up)
        if n is not None:
            r.command, r.observation_age, r.note, r.local_path = n.command, float(n.observation_age), n.note, n.local_path
        if s is not None:
            r.safety, r.reasons = s.state.value, list(s.reasons)
        r.near = self.near.status() if self.near.present else None
        if n is not None and n.prior is not None and self.prediction is not None:
            r.model_path = n.prior.path
            r.model = {"reason": n.prior.reason, "age": round(now - self.prediction.t_obs, 2), "followed": self.nav.cfg.follow_model > 0}
        return r
