"""Robot topics to shared memory. Subscribes only.

Clock. The factory driver stamps the point cloud and the IMU of the MID-360 with the clock of the same device
(both UDP packet types carry the same header), so one offset to the host clock is valid for both. Only the IMU
stream feeds the estimator: its messages are small, frequent and leave immediately, whereas a cloud waits up
to 100 ms for the end of the scan. The cloud is converted with that same estimate. Two estimators would each
settle on a different transport delay and shift the scan against the IMU by milliseconds, which at 1.4 rad/s
is a visible error of the undistorted scan.

Whether the driver really passes on the device stamps has to be verified on the robot. Therefore the lag
arrival - t_end of the clouds is compared with that of the IMU; a difference above `max_stream_skew`
is reported and blocks motion, because the relative time of both streams is then unknown.
"""
from __future__ import annotations

import threading
import time
from collections import Counter, deque
from dataclasses import dataclass, field

import numpy as np

from realtime.runtime import contract
from realtime.synchronization.clock import ClockEstimator

from . import dds
from . import messages as M


class HostClock:
    """Sensor stamp to `time.monotonic()`, smooth enough to integrate over.

    The envelope estimate steps down whenever a message with a shorter transport delay arrives. A step between
    an IMU sample and the scan it belongs to would distort their relative time, so the applied offset follows
    the estimate with a limited rate: 0.5 ms/s shifts a scan against its IMU samples by at most 0.05 ms per
    100 ms that pass between the conversion of the two.

    Messages that were held up keep their correct, old time; consumers judge the age. A larger deviation
    than `max_delay`, or an estimate that drops by more than `step`, means that the sensor clock was changed: the
    mapping is then learned again.
    """

    def __init__(self, warmup: float = 1.0, slew: float = 5e-4, max_delay: float = 3.0, step: float = 0.05):
        self.warmup, self.slew, self.max_delay, self.step = warmup, slew, max_delay, step
        self._est = ClockEstimator(jump=max_delay)
        self._offset: float | None = None
        self._last = self._first = None
        self.resets = 0

    def update(self, stamp: float, arrival: float) -> float | None:
        """Host time of the stamp, or None while the clock is being learned or when the stamp is unusable."""
        before = self._est.resets
        host = self._est.update(stamp, arrival)
        if self._est.resets != before or self._first is None:
            return self._restart(stamp)
        dt = stamp - self._last
        if dt <= 0 or not self.plausible(host, arrival):
            return None
        self._last = stamp
        if stamp - self._first < self.warmup:
            return None
        target = host - stamp
        if self._offset is None:
            self._offset = target
        if abs(target - self._offset) > self.step:
            self._est = ClockEstimator(jump=self.max_delay)
            return self._restart(stamp)
        self._offset += min(max(target - self._offset, -self.slew * dt), self.slew * dt)
        return stamp + self._offset

    def _restart(self, stamp: float) -> None:
        self.resets += self._first is not None
        self._first, self._last, self._offset = stamp, stamp, None

    def plausible(self, host: float, arrival: float) -> bool:
        """Nothing arrives before it was measured, except for the error of the estimate."""
        return -0.02 <= arrival - host <= self.max_delay

    def to_host(self, stamp: float) -> float | None:
        offset = self._offset       # the IMU thread may reset it at any moment
        return None if offset is None else stamp + offset

    @property
    def drift_ppm(self) -> float:
        return self._est.drift_ppm


@dataclass
class SourceConfig:
    low_state_topic: str = dds.LOW_STATE
    imu_period: float = 0.005
    scan_period: float = 0.1
    max_stream_skew: float = 0.15       # plausible difference of the transport delay of cloud and IMU [s]
    joint_period: float = 0.01          # the robot slot is written at most this often [s]
    fsm_timeout: float = 1.0            # older states are reported as unknown [s]
    cloud: M.CloudConfig = field(default_factory=M.CloudConfig)


class SensorHub:
    """Message handlers without DDS: `on_*` receive serialized samples and fill the shared-memory channels.
    Every handler runs in the thread of its own topic."""

    def __init__(self, cfg: SourceConfig | None = None, prefix: str = contract.PREFIX):
        self.cfg = cfg or SourceConfig()
        self.imu_ring = contract.ring(contract.IMU, True, prefix)
        self.scan_ring = contract.ring(contract.SCAN, True, prefix)
        self.robot_slot = contract.slot(contract.ROBOT, True, prefix=prefix)
        self.clock = HostClock()
        self.remote = M.RemoteMonitor()
        self.counts: Counter = Counter()
        self.robot = contract.RobotState()
        self.low: M.LowState | None = None
        self.errors: dict[str, str] = {}
        self._lock = threading.Lock()   # robot state is assembled from three topics
        self._fsm_t = -np.inf
        self._robot_written = 0.0
        self._imu_last = self._scan_last = None
        self._norms: deque = deque(maxlen=400)
        self._lag = {"imu": deque(maxlen=2000), "scan": deque(maxlen=100)}
        self._checked, self._problems = -np.inf, []

    def bad(self, kind: str, error: Exception | str) -> None:
        self.counts[kind] += 1
        self.errors[kind] = str(error)

    # ---- MID-360 --------------------------------------------------------------------------------
    def on_imu(self, data: bytes, arrival: float) -> None:
        try:
            stamp, v, _ = M.decode_imu(data)
        except M.BadMessage as e:
            return self.bad("imu_bad", e)
        self.counts["imu"] += 1
        resets = self.clock.resets
        t = self.clock.update(stamp, arrival)
        self._lag["imu"].append(arrival - stamp)
        self._norms.append(float(np.linalg.norm(v[3:])))
        last, self._imu_last = self._imu_last, stamp
        if self.clock.resets != resets:
            self.counts["clock_reset"] += 1
            self._lag["imu"].clear(), self._lag["scan"].clear()
            self._scan_last = None
            return
        if last is not None:
            if stamp <= last:
                self._imu_last = last
                self.counts["imu_out_of_order"] += 1
            elif stamp - last < 0.5:
                self.counts["imu_lost"] += max(0, round((stamp - last) / self.cfg.imu_period) - 1)
        if t is None:
            self.counts["imu_not_forwarded"] += 1
            return
        self.imu_ring.write(np.array([[t, *v]]), arrival)

    def on_cloud(self, data: bytes, arrival: float) -> None:
        try:
            c = M.decode_cloud(data, self.cfg.cloud)
        except M.BadMessage as e:
            return self.bad("scan_bad", e)
        self.counts["scan"] += 1
        self.counts["points_dropped"] += c.dropped
        self._lag["scan"].append(arrival - c.t_end)
        t0 = self.clock.to_host(c.t0)
        t_end = None if t0 is None else t0 + (c.t_end - c.t0)
        if t0 is None or not self.clock.plausible(t_end, arrival):
            self.counts["scan_not_forwarded"] += 1      # must not become `last`, one odd stamp would block all others
            return
        last = self._scan_last
        if last is not None:
            if c.t0 <= last:
                self.counts["scan_out_of_order"] += 1
                return
            self.counts["scan_lost"] += max(0, round((c.t0 - last) / self.cfg.scan_period) - 1)
        self._scan_last = c.t0
        if len(c.xyz) > contract.MAX_POINTS:
            self.counts["points_dropped"] += len(c.xyz) - contract.MAX_POINTS
        contract.write_scan(self.scan_ring, c.xyz, c.rel_time, t0, t_end, arrival)

    # ---- robot state ----------------------------------------------------------------------------
    def on_low_state(self, data: bytes, arrival: float) -> None:
        try:
            s = M.decode_low_state(data)
        except M.BadMessage as e:
            return self.bad("low_state_bad", e)
        self.counts["low_state"] += 1
        with self._lock:
            frozen = self.low is not None and s.tick == self.low.tick and s.tick != 0
            try:
                self.remote.update(arrival, s.remote, alive=not frozen)
            except M.BadMessage as e:
                self.bad("remote_bad", e)
            if frozen:
                self.counts["low_state_frozen"] += 1     # repeated content must not look alive
                return
            self.low = s
            r = self.robot
            r.t, r.mode_machine = arrival, s.mode_machine
            r.quat_xyzw, r.gyro = s.quat_xyzw.tolist(), s.gyro.tolist()
            self._refresh(arrival)
            if arrival - self._robot_written >= self.cfg.joint_period:
                self._robot_written = arrival
                self.robot_slot.write(s.q, **contract.header(r))

    def _refresh(self, now: float) -> None:
        r = self.robot
        r.remote_t = self.remote.last_valid
        r.remote_active, r.estop = self.remote.active(now), self.remote.estop(now)
        if now - self._fsm_t > self.cfg.fsm_timeout:
            r.fsm_id = r.fsm_mode = None

    def set_fsm(self, fsm_id: int, now: float, fsm_mode: int | None = None) -> None:
        with self._lock:
            self.robot.fsm_id, self.robot.fsm_mode, self._fsm_t = fsm_id, fsm_mode, now

    def on_sport_state(self, data: bytes, arrival: float) -> None:
        try:
            s = M.decode_sport_state(data)
        except M.BadMessage as e:
            return self.bad("sport_state_bad", e)
        self.counts["sport_state"] += 1
        self.set_fsm(s.fsm_id, arrival, s.fsm_mode)

    def on_battery(self, data: bytes, arrival: float) -> None:
        try:
            soc = M.decode_battery(data)
        except M.BadMessage as e:
            return self.bad("battery_bad", e)
        with self._lock:
            self.robot.battery = soc

    def snapshot(self, now: float) -> contract.RobotState:
        """Newest state for the motion gate, independent of the shared-memory write rate."""
        with self._lock:
            self._refresh(now)
            return contract.RobotState(**vars(self.robot))

    # ---- checks ---------------------------------------------------------------------------------
    def stream_skew(self) -> float | None:
        """Difference of the shortest transport delays of cloud and IMU, None before enough data arrived."""
        imu, scan = list(self._lag["imu"]), list(self._lag["scan"])
        if len(imu) < 100 or len(scan) < 5:
            return None
        return min(scan) - min(imu)

    def problems(self) -> list[str]:
        """Conditions under which the sensor data must not be used for motion, evaluated twice per second."""
        now = time.monotonic()
        if now - self._checked < 0.5:
            return self._problems
        self._checked, self._problems = now, []
        out = self._problems
        skew = self.stream_skew()
        if skew is not None and abs(skew) > self.cfg.max_stream_skew:
            out.append("lidar_imu_clock_mismatch")
        norms = list(self._norms)
        if len(norms) >= 200 and not 6.0 < float(np.median(norms)) < 14.0:
            out.append("imu_unit")
        return out

    def close(self) -> None:
        for c in (self.imu_ring, self.scan_ring, self.robot_slot):
            c.close()


class DdsSource:
    def __init__(self, participant: dds.Participant, hub: SensorHub):
        c = hub.cfg
        self.readers = [
            dds.RawReader(participant, dds.IMU, hub.on_imu, 64),
            dds.RawReader(participant, dds.CLOUD, hub.on_cloud, 4),
            dds.RawReader(participant, c.low_state_topic, hub.on_low_state, 8),
            dds.RawReader(participant, dds.SPORT_STATE, hub.on_sport_state, 4),
            dds.RawReader(participant, dds.BATTERY, hub.on_battery, 1),
        ]

    def start(self) -> None:
        for r in self.readers:
            r.start()

    def close(self) -> None:
        for r in self.readers:
            r.close()
