"""CycloneDDS access: topic names, version guard, domain, raw readers and writers."""
from __future__ import annotations

import importlib.metadata
import threading
import time
from collections.abc import Callable
from dataclasses import dataclass

CLOUD = "rt/utlidar/cloud_livox_mid360"
IMU = "rt/utlidar/imu_livox_mid360"
LOW_STATE = "rt/lf/lowstate"
SPORT_STATE = "rt/sportmodestate"
BATTERY = "rt/lf/bmsstate"
SPORT_REQUEST = "rt/api/sport/request"
SPORT_RESPONSE = "rt/api/sport/response"

_XML = """<CycloneDDS><Domain Id="any"><General><Interfaces>
<NetworkInterface name="{}" priority="default" multicast="default"/></Interfaces></General></Domain></CycloneDDS>"""


def require_cyclonedds() -> str:
    """The robot runs CycloneDDS 0.10.2. Endpoints of 11.x crash 0.10.x peers on the same topic (reproduced
    with the official C++ library), which on the robot may include the locomotion controller."""
    try:
        v = importlib.metadata.version("cyclonedds")
    except importlib.metadata.PackageNotFoundError:
        raise SystemExit("cyclonedds is not installed. Version 0.10.x is required, see docs/realtime/g1-adapter.md") from None
    if not v.startswith("0.10."):
        raise SystemExit(f"cyclonedds {v} refused: only 0.10.x may join the robot's DDS domain, 11.x makes 0.10.x peers "
                         "segfault. See docs/realtime/g1-adapter.md for a safe installation.")
    return v


def types() -> dict:
    """Topic types by topic name. Imported late, so that the version guard runs first."""
    from .idl_types import TYPES

    return TYPES


@dataclass
class Participant:
    """One participant on one network interface. `domain` 0 is the robot, simulations use another one."""
    domain: int
    iface: str
    configure: bool = True              # False when the official SDK has already opened the domain in this process

    def __post_init__(self):
        self.version = require_cyclonedds()
        from cyclonedds.domain import Domain, DomainParticipant

        self._domain = Domain(self.domain, _XML.format(self.iface)) if self.configure else None
        self.dp = DomainParticipant(self.domain)

    def topic(self, name: str):
        from cyclonedds.topic import Topic

        return Topic(self.dp, name, types()[name])

    def writer(self, name: str, on_matched: Callable[[int], None] | None = None):
        """Same settings as the official SDK: reliable, keep last 1. `on_matched` gets the number of readers."""
        from cyclonedds.core import Listener, Policy, Qos
        from cyclonedds.pub import DataWriter
        from cyclonedds.util import duration

        qos = Qos(Policy.Reliability.Reliable(duration(milliseconds=100)), Policy.History.KeepLast(1))
        listener = Listener(on_publication_matched=lambda _w, s: on_matched(s.current_count)) if on_matched else None
        return DataWriter(self.dp, self.topic(name), qos, listener)


def write_raw(writer, data: bytes) -> None:
    """Writes a sample that is already serialized."""
    from cyclonedds._clayer import ddspy_write

    code = ddspy_write(writer._ref, data)
    if code < 0:
        raise OSError(f"DDS write failed with {code}")


class RawReader:
    """Delivers serialized samples of one topic from its own thread.

    A blocking wait outside the DDS receive thread replaces the SDK's listener callbacks: slow Python code
    can then delay only its own topic. `depth` samples are buffered by DDS while the thread is not scheduled.
    """

    def __init__(self, participant: Participant, topic: str, callback: Callable[[bytes, float], None], depth: int = 8):
        from cyclonedds.core import InstanceState, Policy, Qos, ReadCondition, SampleState, ViewState, WaitSet
        from cyclonedds.sub import DataReader

        self.name, self.callback, self.count, self.failed = topic, callback, 0, 0
        self.last_error = ""
        # Best effort matches both reliable and best-effort writers and never makes the robot resend.
        self.reader = DataReader(participant.dp, participant.topic(topic), Qos(Policy.Reliability.BestEffort, Policy.History.KeepLast(depth)))
        self._wait = WaitSet(participant.dp)
        self._cond = ReadCondition(self.reader, ViewState.Any | InstanceState.Any | SampleState.NotRead)
        self._wait.attach(self._cond)
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name=topic, daemon=True)

    def start(self) -> "RawReader":
        self._thread.start()
        return self

    def _run(self) -> None:
        from cyclonedds._clayer import ddspy_take

        while not self._stop.is_set():
            self._wait.wait(100_000_000)
            now = time.monotonic()
            taken = ddspy_take(self.reader._ref, 64)
            if isinstance(taken, int):
                self._error(f"take failed with {taken}")
                time.sleep(0.05)
                continue
            for data, info in taken:
                if not info.valid_data:
                    continue
                self.count += 1
                try:
                    self.callback(data, now)
                except Exception as e:      # one bad message must not end the stream
                    self._error(f"{type(e).__name__}: {e}")

    def _error(self, text: str) -> None:
        self.failed += 1
        self.last_error = text

    def close(self) -> None:
        self._stop.set()
        if self._thread.is_alive():
            self._thread.join(1.0)
