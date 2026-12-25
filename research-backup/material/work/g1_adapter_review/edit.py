from pathlib import Path
R=Path("/home/user/G1/realtime/g1_adapter")
def sub(f, pairs):
    p=R/f; s=p.read_text()
    for a,b in pairs:
        assert s.count(a)==1,(f,s.count(a),a[:80]); s=s.replace(a,b)
    p.write_text(s)
sub("motion.py",[
('''class MotionGate:
    """Every condition is checked in every cycle, and all violated ones are reported.

    A takeover or an emergency stop closes the gate until the safety supervisor has left the state "active"
    once. The supervisor latches on both events, so this only requires that it has noticed; it works
    without trusting that it did.
    """

    def __init__(self, permit: Permit, cfg: GateConfig | None = None):
        self.permit, self.cfg = permit, cfg or GateConfig()
        self.latched: set[str] = set()
''','''DISARMED = ("init", "ready", "latched")     # supervisor states that only an explicit arm() turns into "active"


def _seconds(x) -> float:
    """A time from an untrusted header; anything that is not a number becomes NaN and fails every comparison."""
    return float(x) if isinstance(x, (int, float)) else math.nan


class MotionGate:
    """Every condition is checked in every cycle, and all violated ones are reported.

    A takeover, an emergency stop and the start of this process close the gate until the safety supervisor
    reports, in a header written after the event, a state from which only the operator can arm it again.
    "hold" does not count: the supervisor returns from it to "active" by itself, possibly without having
    seen the takeover.
    """

    def __init__(self, permit: Permit, cfg: GateConfig | None = None):
        self.permit, self.cfg = permit, cfg or GateConfig()
        self.latched: set[str] = {"start"}
        self._event: float | None = None    # time of the newest event that latched
'''),
('''        state = (header or {}).get("state")
        if robot.remote_active:
            self.latched.add("takeover")
        if robot.estop:
            self.latched.add("estop")
        if state is not None and state != "active" and not (robot.remote_active or robot.estop):
            self.latched.clear()
''','''        state, released = (header or {}).get("state"), _seconds((header or {}).get("t"))
        if self._event is None or robot.remote_active or robot.estop:
            self._event = now
        if robot.remote_active:
            self.latched.add("takeover")
        if robot.estop:
            self.latched.add("estop")
        if state in DISARMED and self._event < released <= now + 0.02:
            self.latched.clear()
'''),
('''            age = now - float(header.get("t", -math.inf))
            if not -0.02 <= age <= c.command_timeout:
                why.append("command_stale")
            if state != "active":
                why.append("supervisor_not_active")
            if np.shape(command) != (3,) or not np.isfinite(command).all():
                why.append("command_invalid")
        if not 0 <= now - robot.t <= c.robot_timeout:
''','''            if not -0.02 <= now - released <= c.command_timeout:
                why.append("command_stale")
            if state != "active":
                why.append("supervisor_not_active")
            kind = getattr(getattr(command, "dtype", None), "kind", "")
            if np.shape(command) != (3,) or kind not in "fiu" or not kind or not np.isfinite(command).all():
                why.append("command_invalid")
        # The reader threads run in parallel, a message may be slightly newer than `now`.
        if not -0.02 <= now - robot.t <= c.robot_timeout:
'''),
('''        if robot.remote_t is None or now - robot.remote_t > c.remote_timeout:
''','''        if robot.remote_t is None or not now - robot.remote_t <= c.remote_timeout:
'''),
('''    def _call(self, api: int, parameter: dict) -> tuple[int, str]:
''','''    def _call(self, api: int, parameter: dict) -> tuple[int, str]:
        if api not in (self._GET_FSM_ID, self._SET_VELOCITY):
            raise ValueError(f"API {api} refused")
'''),
('''    max_failures: int = 2               # consecutive failed calls until only zeros are sent
''','''    max_failures: int = 2               # consecutive failed calls until only zeros are sent
    max_send_delay: float = 0.1         # a movement that is not sent this soon after its decision becomes a zero [s]
'''),
('''            wake = self._target is None
            self._target, self._expiry = np.array(v, float), now + self.cfg.target_timeout
            # Braking does not wait for the next period.
            self._urgent |= bool((np.abs(self._target) < np.abs(self.last_velocity) - self.cfg.brake_step).any())
''','''            wake = self._target is None
            self._target, self._expiry = np.array(v, float), now + self.cfg.target_timeout
            self._zeros = 0         # pending zeros would otherwise count as a due stop and disable the pacing
            # Braking and reversing do not wait for the next period.
            last, step = self.last_velocity, self.cfg.brake_step
            self._urgent |= bool(((np.abs(self._target) < np.abs(last) - step) | ((self._target * last < 0) & (np.abs(last) > step))).any())
'''),
('''            self._send(v)

    def _send(self, v: np.ndarray) -> None:
        t = self._busy_since = time.monotonic()
''','''            self._send(v, now)

    def _send(self, v: np.ndarray, decided: float) -> None:
        t = self._busy_since = time.monotonic()
        if t - decided > self.cfg.max_send_delay:   # the process was suspended in between
            v = np.zeros(3)
            self.limiter.reset()
'''),
('''        last = threading.Thread(target=self._send, args=(np.zeros(3),), daemon=True)
''','''        last = threading.Thread(target=self._send, args=(np.zeros(3), time.monotonic()), daemon=True)
'''),
('''    except (OSError, tomllib.TOMLDecodeError, AttributeError, TypeError) as e:
''','''    except (OSError, ValueError, AttributeError, TypeError) as e:
'''),
])
sub("__main__.py",[
('''import argparse
import json
''','''import argparse
import fcntl
import json
'''),
('''class CommandInput:
    """Attaches to the command slot, which the perception process creates before or after this one."""
''','''def lock_instance(name: str):
    """Exclusive lock for the life of the process. A second adapter would delete the channels of the first one,
    and two live ones would both command the robot."""
    path = f"/dev/shm/{name}.lock"
    try:
        f = os.fdopen(os.open(path, os.O_CREAT | os.O_RDWR, 0o666), "r+")
        fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError as e:
        raise SystemExit(f"another adapter is running or {path} is not accessible: {e}") from None
    return f


class CommandInput:
    """Attaches to the command slot, which the perception process creates before or after this one."""
'''),
('''            if inode != self._inode:
                if self._slot is not None:
                    self._slot.close()
                self._slot = contract.slot(contract.COMMAND, prefix=self.prefix) if inode else None
                self._inode = inode
        item = self._slot.read() if self._slot is not None else None
        if item is None:
            return False
        self.header, self.command = item
        return True
''','''            if inode != self._inode:
                if self._slot is not None:
                    self._slot.close()
                self._slot = self._inode = None
                try:
                    if inode:
                        self._slot, self._inode = contract.slot(contract.COMMAND, prefix=self.prefix), inode
                except (OSError, ValueError):       # just deleted, or created but not sized yet: next attempt
                    pass
        try:
            item = self._slot.read() if self._slot is not None else None
        except (ValueError, KeyError, TypeError, struct.error):     # not written by contract.slot
            item = {}, None
        if item is None:
            return False
        self.header, self.command = item
        t = self.header.get("t")
        if isinstance(t, (int, float)) and t > time.monotonic() + 0.02:
            self.header["t"] = None         # a stamp in the future must not become valid when that time comes
        return True
'''),
('''import signal
import threading
''','''import signal
import struct
import threading
'''),
('''    def step(self, now: float) -> None:
        new = self.input.poll(now)
        robot = self.hub.snapshot(now)
        d = self.gate''','''    def step(self) -> None:
        new = self.input.poll(time.monotonic())
        robot = self.hub.snapshot(time.monotonic())
        now = time.monotonic()      # after the inputs, so that none of them is newer than `now`
        d = self.gate'''),
('''            self.step(now)
''','''            self.step()
'''),
('''        fsm = port.fsm_id()
        if fsm is not None:
''','''        try:
            fsm = port.fsm_id()
        except Exception as e:      # the state then becomes unknown, which blocks motion; keep asking
            hub.bad("fsm_rpc_bad", e)
            continue
        if fsm is not None:
'''),
('''        p.error("--rate must be between 10 and 20 Hz")
''','''        p.error("--rate must be between 10 and 20 Hz")
    if not 0.02 <= a.rpc_timeout <= 0.3:        # a zero has to wait until the call before it has timed out
        p.error("--rpc-timeout must be between 0.02 and 0.3 s")
'''),
('''    stop = threading.Event()
    for s in''','''    locks = [lock_instance(f"{a.prefix}{contract.ADAPTER}")]
    if not static:
        locks.append(lock_instance(f"g1_adapter_live_domain{a.domain}"))

    stop = threading.Event()
    for s in'''),
('''        hub.close()
    return 0
''','''        hub.close()
        for f in locks:
            f.close()
    return 0
'''),
])
sub("dds_source.py",[
('''        return None if self._offset is None else stamp + self._offset
''','''        offset = self._offset       # the IMU thread may reset it at any moment
        return None if offset is None else stamp + offset
'''),
('''        last = self._scan_last
        if last is not None and c.t0 <= last and last - c.t0 < 0.5:
            self.counts["scan_out_of_order"] += 1
            return
        if last is not None and 0 < c.t0 - last < 5.0:
            self.counts["scan_lost"] += max(0, round((c.t0 - last) / self.cfg.scan_period) - 1)
        self._scan_last = c.t0
        self._lag["scan"].append(arrival - c.t_end)
        t0, t_end = self.clock.to_host(c.t0), self.clock.to_host(c.t_end)
        if t0 is None or not self.clock.plausible(t_end, arrival):
            self.counts["scan_not_forwarded"] += 1
            return
''','''        self._lag["scan"].append(arrival - c.t_end)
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
'''),
('''            if self.low is not None and s.tick == self.low.tick and s.tick:
                self.counts["low_state_frozen"] += 1     # repeated content must not look alive
                return
            self.low = s
            try:
                self.remote.update(arrival, s.remote)
            except M.BadMessage as e:
                self.bad("remote_bad", e)
''','''            frozen = self.low is not None and s.tick == self.low.tick and s.tick != 0
            try:
                self.remote.update(arrival, s.remote, alive=not frozen)
            except M.BadMessage as e:
                self.bad("remote_bad", e)
            if frozen:
                self.counts["low_state_frozen"] += 1     # repeated content must not look alive
                return
            self.low = s
'''),
])
sub("messages.py",[
('''    def update(self, now: float, raw: bytes) -> None:
        r = decode_remote(raw)
        if r is None:
            return
        self.last_valid = now
''','''    def update(self, now: float, raw: bytes, alive: bool = True) -> None:
        """`alive` is False for a repeated message: it proves no radio link, but a stop in it still counts."""
        r = decode_remote(raw)
        if r is None:
            return
        if alive:
            self.last_valid = now
'''),
])
sub("probe.py",[
('''    arrival: list = field(default_factory=list)
    stamp: list = field(default_factory=list)
''','''    arrival: list = field(default_factory=list)
    stamp: list = field(default_factory=list)
    stamp_arrival: list = field(default_factory=list)       # arrival of the messages in `stamp`, bad ones are missing
'''),
('''                decode(rec, data)
''','''                decode(rec, data)
                if len(rec.stamp) > len(rec.stamp_arrival):
                    rec.stamp_arrival.append(arrival)
'''),
('''    s = np.array(r.stamp)
    if len(s) == len(a):
''','''    s, sa = np.array(r.stamp), np.array(r.stamp_arrival)
    if len(s) >= 3:
'''),
('''        lag = a - s
''','''        lag = sa - s
'''),
('''        k, span = len(a) // 3, a[-1] - a[0] ''','''        k, span = len(sa) // 3, sa[-1] - sa[0] '''),
('''        skew = (np.array(c.arrival)[-len(spans):] - np.array(c.stamp) - spans).min() - (np.array(i.arrival)[-len(i.stamp):] - np.array(i.stamp)).min()
''','''        skew = (np.array(c.stamp_arrival) - np.array(c.stamp) - spans).min() - (np.array(i.stamp_arrival) - np.array(i.stamp)).min()
'''),
])
