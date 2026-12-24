"""The only code path that can move the robot: permission gate, hard limits, sender thread, RPC port.

Default is shadow mode: commands are evaluated and logged, nothing is transmitted and no RPC endpoint exists.
The RPC port knows two calls, SetVelocity and the read-only GetFsmId. Damping, zero torque and mode switches
are not implemented here on purpose, they make a standing humanoid fall and stay with the operator.
"""
from __future__ import annotations

import json
import math
import os
import socket
import threading
import time
import tomllib
from collections import deque
from dataclasses import dataclass, field
from pathlib import Path
from typing import Protocol

import numpy as np

from realtime.runtime.contract import RobotState

CONFIRM_VARIABLE = "G1_ADAPTER_LIVE"
CONFIRM_PHRASE = "I-ACCEPT-THAT-THE-ROBOT-MOVES"


# ---- permission ------------------------------------------------------------------------------------
@dataclass
class Permit:
    """Conditions that are fixed when the process starts."""
    flag: bool = False                  # --live
    phrase: bool = False                # environment variable
    robot: str | None = None            # name of the matching registry entry
    mode_machine: int | None = None     # hardware variant required by that entry
    error: str = ""


def host_identity() -> dict[str, str | None]:
    """Host name and Jetson module serial of the computer that runs the adapter."""
    try:
        serial = Path("/sys/firmware/devicetree/base/serial-number").read_text().strip("\0 \n") or None
    except OSError:
        serial = None
    return {"hostname": socket.gethostname(), "serial": serial}


def make_permit(live: bool, registry: Path | None, environ=os.environ, identity: dict | None = None) -> Permit:
    """`registry` is a TOML file with [[robot]] tables: name, hostname and/or serial, optional mode_machine."""
    p = Permit(flag=live, phrase=environ.get(CONFIRM_VARIABLE) == CONFIRM_PHRASE)
    if registry is None:
        return p
    me = identity or host_identity()
    try:
        entries = tomllib.loads(registry.read_text()).get("robot", [])
        for e in entries:
            keys = [k for k in ("serial", "hostname") if e.get(k)]
            if keys and all(e[k] == me[k] for k in keys):
                p.robot, p.mode_machine = str(e.get("name", e[keys[0]])), e.get("mode_machine")
                break
    except (OSError, ValueError, AttributeError, TypeError) as e:
        p.error = f"registry unreadable: {e}"
    return p


@dataclass
class GateConfig:
    walking_fsm: tuple = (500, 501, 801)
    command_timeout: float = 0.25       # age of the release by the safety gate [s]
    robot_timeout: float = 0.30         # age of the low state [s]
    remote_timeout: float = 0.50        # age of the last valid remote frame [s]


@dataclass
class Decision:
    live: bool
    velocity: np.ndarray                # zero unless live
    reasons: list[str]


DISARMED = ("init", "ready", "latched")     # supervisor states that only an explicit arm() turns into "active"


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

    def static_reasons(self) -> list[str]:
        p = self.permit
        out = []
        if not p.flag:
            out.append("no_live_flag")
        if not p.phrase:
            out.append("no_confirmation")
        if p.robot is None:
            out.append("robot_not_registered")
        return out

    def evaluate(self, now: float, command: np.ndarray | None, header: dict | None, robot: RobotState, problems=()) -> Decision:
        c = self.cfg
        state, released = (header or {}).get("state"), _seconds((header or {}).get("t"))
        if self._event is None or robot.remote_active or robot.estop:
            self._event = now
        if robot.remote_active:
            self.latched.add("takeover")
        if robot.estop:
            self.latched.add("estop")
        if state in DISARMED and self._event < released <= now + 0.02:
            self.latched.clear()

        why = self.static_reasons()
        if command is None or header is None:
            why.append("no_command")
        else:
            if not -0.02 <= now - released <= c.command_timeout:
                why.append("command_stale")
            if state != "active":
                why.append("supervisor_not_active")
            kind = getattr(getattr(command, "dtype", None), "kind", "")
            if np.shape(command) != (3,) or kind not in "fiu" or not kind or not np.isfinite(command).all():
                why.append("command_invalid")
        # The reader threads run in parallel, a message may be slightly newer than `now`.
        if not -0.02 <= now - robot.t <= c.robot_timeout:
            why.append("robot_state_stale")
        if robot.fsm_id not in c.walking_fsm:
            why.append("not_walking" if robot.fsm_id is not None else "fsm_unknown")
        if self.permit.mode_machine is not None and robot.mode_machine != self.permit.mode_machine:
            why.append("wrong_robot_variant")
        if robot.remote_t is None or not now - robot.remote_t <= c.remote_timeout:
            why.append("remote_offline")
        if robot.remote_active:
            why.append("remote_active")
        if robot.estop:
            why.append("estop")
        why += [f"{x}_latched" for x in sorted(self.latched)]
        why += list(problems)
        live = not why
        return Decision(live, np.array(command, float) if live else np.zeros(3), why)


# ---- limits ----------------------------------------------------------------------------------------
@dataclass
class LimitConfig:
    """Independent of planner and supervisor. Below 0.6 m/s because the real stopping distance is unknown."""
    v_max: tuple = (0.60, 0.30, 0.70)   # |vx|, |vy| [m/s], |wz| [rad/s]
    v_back: float = 0.30                # backwards; the LiDAR sees people there, but no low obstacles close to the feet [m/s]
    acc: tuple = (0.8, 0.8, 2.0)        # when speeding up; slowing down is never delayed
    max_dt: float = 0.15                # a late cycle must not allow a larger step [s]


class Limiter:
    def __init__(self, cfg: LimitConfig | None = None):
        self.cfg = cfg or LimitConfig()
        self.last = np.zeros(3)
        self._t: float | None = None

    def reset(self) -> None:
        self.last, self._t = np.zeros(3), None

    def step(self, v: np.ndarray, now: float) -> np.ndarray:
        c = self.cfg
        if not np.isfinite(v).all():
            self.reset()
            return np.zeros(3)
        dt = min(max(now - self._t, 0.0), c.max_dt) if self._t is not None else 0.05
        self._t = now
        v = np.clip(v, [-c.v_back, -c.v_max[1], -c.v_max[2]], c.v_max)
        base = np.where(v * self.last > 0, self.last, 0.0)      # a reversal starts again from zero
        grow = np.abs(v) - np.abs(base)
        v = np.where(grow > 0, np.sign(v) * (np.abs(base) + np.minimum(grow, np.array(c.acc) * dt)), v)
        self.last = v
        return v.copy()


# ---- RPC -------------------------------------------------------------------------------------------
class VelocityPort(Protocol):
    def set_velocity(self, vx: float, vy: float, omega: float, duration: float) -> int: ...


RPC_SEND, RPC_TIMEOUT, RPC_API_MISMATCH = 3102, 3104, 3105     # numbering of the official SDK
MAX_DURATION = 0.5


class DdsSportPort:
    """Client of the `sport` service with exactly two calls.

    The official Python client is not used: it keeps every timed-out request in a dictionary forever and polls
    in steps of 100 ms while the robot is not connected. Calls block for at most `timeout`; both calls may be
    used from different threads.
    """

    _GET_FSM_ID, _SET_VELOCITY = 7001, 7105

    def __init__(self, participant, timeout: float = 0.15):
        from . import dds

        self.timeout = timeout
        self._servers = 0
        self._writer = participant.writer(dds.SPORT_REQUEST, self._on_matched)
        self._pending: dict[int, list] = {}
        self._cv = threading.Condition()
        self._id = time.monotonic_ns()
        self._reader = dds.RawReader(participant, dds.SPORT_RESPONSE, self._on_response, 16).start()

    def _on_matched(self, count: int) -> None:
        self._servers = count

    def _on_response(self, data: bytes, _arrival: float) -> None:
        from .messages import Cdr

        c = Cdr(data)
        rid, api, code = c.get("q"), c.get("q"), c.get("i")
        with self._cv:
            if rid in self._pending:        # responses are broadcast to all clients
                self._pending[rid] = [api, code, c.text()]
                self._cv.notify_all()

    def _call(self, api: int, parameter: dict) -> tuple[int, str]:
        if api not in (self._GET_FSM_ID, self._SET_VELOCITY):
            raise ValueError(f"API {api} refused")
        from unitree_sdk2py.idl.unitree_api.msg.dds_ import Request_, RequestHeader_, RequestIdentity_, RequestLease_, RequestPolicy_

        with self._cv:
            self._id = rid = max(self._id + 1, time.monotonic_ns())
            self._pending[rid] = []
        try:
            if not self._servers:
                return RPC_SEND, ""         # nobody listens; reported at once instead of blocking
            self._writer.write(Request_(RequestHeader_(RequestIdentity_(rid, api), RequestLease_(0), RequestPolicy_(0, False)),
                                        json.dumps(parameter), []))
            with self._cv:
                if not self._cv.wait_for(lambda: self._pending[rid], self.timeout):
                    return RPC_TIMEOUT, ""
                got, code, text = self._pending[rid]
            return (code, text) if got == api else (RPC_API_MISMATCH, "")
        finally:
            with self._cv:
                self._pending.pop(rid, None)

    def set_velocity(self, vx: float, vy: float, omega: float, duration: float) -> int:
        if not 0.0 < duration <= MAX_DURATION:
            raise ValueError(f"duration {duration} s refused, it is the only watchdog on the robot")
        return self._call(self._SET_VELOCITY, {"velocity": [float(vx), float(vy), float(omega)], "duration": float(duration)})[0]

    def fsm_id(self) -> int | None:
        code, text = self._call(self._GET_FSM_ID, {})
        try:
            return int(json.loads(text)["data"]) if code == 0 else None
        except (ValueError, KeyError, TypeError):
            return None

    def close(self) -> None:
        self._reader.close()


# ---- sender ----------------------------------------------------------------------------------------
@dataclass
class SinkConfig:
    rate: float = 15.0                  # [Hz], requests can get lost and are therefore repeated
    duration: float = 0.4               # the robot stops by itself after this time [s]
    target_timeout: float = 0.25        # the main loop must refresh the target this often [s]
    zero_repeats: int = 3
    brake_step: float = 0.05            # a reduction by more than this is sent at once [m/s, rad/s]
    max_failures: int = 2               # consecutive failed calls until only zeros are sent
    max_send_delay: float = 0.1         # a movement that is not sent this soon after its decision becomes a zero [s]
    limits: LimitConfig = field(default_factory=LimitConfig)


class SportSink:
    """Sends velocities from its own thread, so that a blocked call never holds up the caller.

    States: idle (silent, so that the operator's remote is not disturbed), driving, stopping (a few zeros,
    then idle). After repeated failures only zeros are sent until one is acknowledged: a request that sits
    in a queue may be executed late, and then it must not be a movement.
    """

    def __init__(self, port: VelocityPort, cfg: SinkConfig | None = None):
        self.port, self.cfg = port, cfg or SinkConfig()
        if not 1.0 / self.cfg.rate < self.cfg.duration <= MAX_DURATION:
            raise ValueError("duration must cover one period and must not exceed 0.5 s")
        self.limiter = Limiter(self.cfg.limits)
        self._cv = threading.Condition()
        self._target: np.ndarray | None = None
        self._expiry = -math.inf
        self._zeros = 0
        self._urgent = False
        self._closing = False
        self.sent = self.failures = self.in_row = 0
        self.last_code: int | None = None
        self.last_error = ""
        self.last_velocity = np.zeros(3)
        self.rpc_ms: deque = deque(maxlen=300)
        self._busy_since: float | None = None
        self._thread = threading.Thread(target=self._run, name="sport-sink", daemon=True)

    def start(self) -> "SportSink":
        self._thread.start()
        return self

    # ---- called by the main loop, never blocks on the RPC ----
    def drive(self, v: np.ndarray, now: float) -> None:
        with self._cv:
            if self._closing:
                return
            wake = self._target is None
            self._target, self._expiry = np.array(v, float), now + self.cfg.target_timeout
            self._zeros = 0         # pending zeros would otherwise count as a due stop and disable the pacing
            # Braking and reversing do not wait for the next period.
            last, step = self.last_velocity, self.cfg.brake_step
            self._urgent |= bool(((np.abs(self._target) < np.abs(last) - step) | ((self._target * last < 0) & (np.abs(last) > step))).any())
            if wake or self._urgent:
                self._cv.notify()

    def stop(self) -> None:
        with self._cv:
            if self._target is not None:
                self._begin_stop()

    def _begin_stop(self) -> None:
        self._target, self._zeros = None, self.cfg.zero_repeats
        self.limiter.reset()
        self._cv.notify()

    @property
    def failing(self) -> bool:
        return self.in_row >= self.cfg.max_failures

    def stuck(self, now: float) -> bool:
        t = self._busy_since
        return t is not None and now - t > 1.0

    # ---- thread ----
    def _run(self) -> None:
        period = 1.0 / self.cfg.rate
        due = time.monotonic()
        while True:
            with self._cv:
                while self._target is None and not self._zeros and not self._closing:
                    self._cv.wait()
                if self._target is None and not self._zeros and self._closing:
                    return
                now = time.monotonic()
                wait = due - now
                if wait > 0 and not self._urgent and self._zeros < self.cfg.zero_repeats:    # the first zero goes out at once
                    self._cv.wait(wait)
                    continue
                if self._target is not None and now > self._expiry:
                    self._begin_stop()          # the main loop hangs
                if self._target is None:
                    self._zeros -= 1
                    v = np.zeros(3)
                else:
                    v = np.zeros(3) if self.failing else self.limiter.step(self._target, now)
                    if self.failing:
                        self.limiter.reset()
                self._urgent = False
            due = max(due + period, now)
            self._send(v, now)

    def _send(self, v: np.ndarray, decided: float) -> None:
        t = self._busy_since = time.monotonic()
        if t - decided > self.cfg.max_send_delay:   # the process was suspended in between
            v = np.zeros(3)
            self.limiter.reset()
        try:
            code = int(self.port.set_velocity(*v.tolist(), self.cfg.duration))
        except Exception as e:          # an unknown failure counts as not delivered
            code, self.last_error = -1, f"{type(e).__name__}: {e}"
        self._busy_since = None
        self.rpc_ms.append((time.monotonic() - t) * 1e3)
        self.sent += 1
        self.last_code, self.last_velocity = code, v
        self.in_row = 0 if code == 0 else self.in_row + 1
        self.failures += code != 0

    def close(self, timeout: float = 1.0) -> bool:
        """Zero velocity, then the thread ends. Returns False when the RPC is stuck; the robot then stops
        because the last command expires after `duration`."""
        with self._cv:
            self._closing = True
            if self._target is not None:
                self._begin_stop()
            self._cv.notify()
        if not self._thread.is_alive():
            return True
        self._thread.join(timeout)
        if not self._thread.is_alive():
            return True
        last = threading.Thread(target=self._send, args=(np.zeros(3), time.monotonic()), daemon=True)
        last.start()
        last.join(0.3)
        return False
