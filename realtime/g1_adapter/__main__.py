"""Adapter process between the robot's DDS topics and the shared-memory channels.

    python -I -m realtime.g1_adapter --iface eth0                 # robot, read only, shadow mode
    python -I -m realtime.g1_adapter --mock                       # mock robot, domain 1 on the loopback

Real motion needs --live, the confirmation variable, a registered robot and all run-time conditions of
`motion.MotionGate`; the procedure is in docs/realtime/g1-adapter.md.
"""
from __future__ import annotations

import argparse
import fcntl
import json
import os
import signal
import threading
import time
from pathlib import Path

import numpy as np

from realtime.runtime import contract

from . import dds
from .dds_source import DdsSource, SensorHub, SourceConfig
from .motion import CONFIRM_VARIABLE, DdsSportPort, MotionGate, SinkConfig, SportSink, host_identity, make_permit


def lock_instance(name: str):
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

    def __init__(self, prefix: str):
        self.prefix, self._slot, self._inode = prefix, None, None
        self._checked = -np.inf
        self.command = self.header = None

    def poll(self, now: float) -> bool:
        path = f"/dev/shm/{self.prefix}{contract.COMMAND}"
        if now - self._checked > 0.5:           # also notices a restarted writer, which creates a new segment
            self._checked = now
            try:
                inode = os.stat(path).st_ino
            except FileNotFoundError:
                inode = None
            if inode != self._inode:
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
        except Exception:           # not written by contract.slot; without a header nothing moves
            item = {}, None
        if item is None:
            return False
        self.header, self.command = item
        t = self.header.get("t")
        if isinstance(t, (int, float)) and t > time.monotonic() + 0.02:
            self.header["t"] = None         # a stamp in the future must not become valid when that time comes
        return True


class Adapter:
    """Main loop. All blocking work (DDS, RPC, file output) happens elsewhere or is bounded."""

    def __init__(self, hub: SensorHub, gate: MotionGate, sink: SportSink | None, prefix: str = contract.PREFIX,
                 rate: float = 100.0, log: Path | None = None):
        self.hub, self.gate, self.sink, self.period = hub, gate, sink, 1.0 / rate
        self.input = CommandInput(prefix)
        self.status_slot = contract.slot(contract.ADAPTER, True, prefix=prefix)
        self.status = contract.AdapterStatus(0.0)
        self.rejected = self.commands = 0
        self._log = log.open("a", buffering=1) if log else None
        self._reasons: list | None = None
        self._next_status = 0.0
        self.loop_ms_max = 0.0

    def step(self) -> None:
        new = self.input.poll(time.monotonic())
        robot = self.hub.snapshot(time.monotonic())
        now = time.monotonic()      # after the inputs, so that none of them is newer than `now`
        d = self.gate.evaluate(now, self.input.command, self.input.header, robot, self.hub.problems())
        if self.sink is not None:
            if d.live:
                self.sink.drive(d.velocity, now)
            else:
                self.sink.stop()
            if self.sink.failing:
                d.reasons.append("rpc_failing")
            if self.sink.stuck(now):
                d.reasons.append("rpc_stuck")
        if new:
            self.commands += 1
            self.rejected += not d.live
            if self._log:
                self._log.write(json.dumps({"t": round(now, 4), "command": np.asarray(self.input.command).tolist(), "live": d.live,
                                            "reasons": d.reasons, "state": self.input.header.get("state")}) + "\n")
        changed = d.reasons != self._reasons
        if changed:
            print(f"[{now:.3f}] {'LIVE' if d.live else 'shadow'}: {', '.join(d.reasons) or 'all conditions met'}", flush=True)
            self._reasons = list(d.reasons)
        if changed or now >= self._next_status:
            self._next_status = now + 0.1
            self._publish(now, d)

    def _publish(self, now: float, d) -> None:
        s = self.status
        s.t, s.shadow, s.reasons, s.rejected = now, not d.live, d.reasons, self.rejected
        if self.sink is not None:
            s.sent, s.last_code = self.sink.sent, self.sink.last_code
            ms = list(self.sink.rpc_ms)
            if ms:
                s.rpc_ms_p50, s.rpc_ms_p95 = (round(float(v), 2) for v in np.percentile(ms, [50, 95]))
        self.status_slot.write(np.zeros(0), **contract.header(s))

    def run(self, stop: threading.Event, duration: float = float("inf")) -> None:
        end = time.monotonic() + duration
        due = time.monotonic()
        while not stop.is_set() and (now := time.monotonic()) < end:
            self.step()
            self.loop_ms_max = max(self.loop_ms_max, (time.monotonic() - now) * 1e3)
            due = max(due + self.period, now)
            stop.wait(max(0.0, due - time.monotonic()))

    def close(self) -> None:
        if self.sink is not None and not self.sink.close():
            print("RPC stuck at exit, the robot stops when the last command expires", flush=True)
        self.status_slot.close()
        if self._log:
            self._log.close()


def poll_fsm(port: DdsSportPort, hub: SensorHub, stop: threading.Event) -> None:
    """Fallback for firmware that does not publish rt/sportmodestate."""
    while not stop.wait(0.4):
        if hub.counts["sport_state"]:
            continue
        try:
            fsm = port.fsm_id()
        except Exception as e:      # the state then becomes unknown, which blocks motion; keep asking
            hub.bad("fsm_rpc_bad", e)
            continue
        if fsm is not None:
            hub.set_fsm(fsm, time.monotonic())


def print_summary(hub: SensorHub, source: DdsSource, adapter: Adapter) -> None:
    sink, skew = adapter.sink, hub.stream_skew()
    errors = hub.errors | {r.name: r.last_error for r in source.readers if r.failed}
    if sink and sink.last_error:
        errors["rpc"] = sink.last_error
    print(json.dumps({"counts": dict(hub.counts), "errors": errors, "commands": adapter.commands, "rejected": adapter.rejected,
                      "sent": sink.sent if sink else 0, "rpc_failures": sink.failures if sink else 0,
                      "loop_ms_max": round(adapter.loop_ms_max, 2), "stream_skew_ms": None if skew is None else round(1e3 * skew, 2),
                      "drift_ppm": round(hub.clock.drift_ppm, 1)}), flush=True)


def main(argv=None) -> int:
    p = argparse.ArgumentParser(prog="realtime.g1_adapter", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--domain", type=int, default=0, help="DDS domain, 0 is the robot")
    p.add_argument("--iface", default="eth0", help="network interface of the robot network")
    p.add_argument("--mock", action="store_true", help="mock robot: domain 1 on lo unless given otherwise")
    p.add_argument("--prefix", default=contract.PREFIX, help="prefix of the shared-memory channels")
    p.add_argument("--low-state", default=dds.LOW_STATE, choices=[dds.LOW_STATE, "rt/lowstate"])
    p.add_argument("--live", action="store_true", help=f"allow motion; also needs {CONFIRM_VARIABLE} and --robots")
    p.add_argument("--robots", type=Path, help="TOML registry of the robots that may be moved")
    p.add_argument("--rate", type=float, default=15.0, help="repetition rate of the velocity command [Hz], 10 to 20")
    p.add_argument("--rpc-timeout", type=float, default=0.15)
    p.add_argument("--duration", type=float, default=float("inf"), help="end after this many seconds")
    p.add_argument("--log", type=Path, help="append every command and decision to this JSONL file")
    a = p.parse_args(argv)
    if a.mock:
        a.domain, a.iface = a.domain or 1, "lo"
    if not 10.0 <= a.rate <= 20.0:
        p.error("--rate must be between 10 and 20 Hz")
    if not 0.02 <= a.rpc_timeout <= 0.3:        # a zero has to wait until the call before it has timed out
        p.error("--rpc-timeout must be between 0.02 and 0.3 s")

    permit = make_permit(a.live, a.robots)
    gate = MotionGate(permit)
    static = gate.static_reasons()
    print(f"cyclonedds {dds.require_cyclonedds()}, domain {a.domain}, interface {a.iface}, "
          f"{'motion possible for ' + permit.robot if not static else 'shadow mode: ' + ', '.join(static)}", flush=True)
    if a.live and permit.robot is None:
        print(f"this computer: {host_identity()}; {permit.error or 'no matching entry in the registry'}", flush=True)

    locks = [lock_instance(f"{a.prefix}{contract.ADAPTER}")]
    if not static:
        locks.append(lock_instance(f"g1_adapter_live_domain{a.domain}"))

    stop = threading.Event()
    for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(s, lambda *_: stop.set())
    participant = dds.Participant(a.domain, a.iface)
    hub = SensorHub(SourceConfig(low_state_topic=a.low_state), a.prefix)
    source = adapter = port = sink = None
    try:
        source = DdsSource(participant, hub)
        if not static:              # without permission not even the RPC endpoint is created
            port = DdsSportPort(participant, a.rpc_timeout)
            sink = SportSink(port, SinkConfig(rate=a.rate)).start()
            threading.Thread(target=poll_fsm, args=(port, hub, stop), daemon=True).start()
        adapter = Adapter(hub, gate, sink, a.prefix, log=a.log)
        source.start()
        adapter.run(stop, a.duration)
    finally:
        stop.set()
        if adapter is not None:
            adapter.close()         # zero velocity first, everything else afterwards
        for x in (source, port):
            if x is not None:
                x.close()
        if adapter is not None:
            print_summary(hub, source, adapter)
        hub.close()
        for f in locks:
            f.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
