"""Runs a slow model on another machine, for the ones that do not fit on the robot.

    robot    RemoteModel ───── newest picture as JPEG, small header ────> Host ── ModelWorker ── model    GPU machine
                         <──── answer, and a sign of life every 0.1 s ───

Only what the robot can do without may come this way. Odometry, obstacles and the safety gate stay on the robot. An answer is
used like that of a local model: with the pose at which the picture was taken, and only while it is young enough. So a
broken link costs the answer that is under way and nothing else.

One request is under way at a time, and the next one carries the newest picture: that gives the youngest answers. A radio link
that drops out does not end a connection, it falls silent. After `silence` seconds the robot opens a new one, and the host gives
up the old one for it. The model with everything it has loaded stays.

On the GPU machine:

    python -m realtime.vision.remote FACTORY --args '{"weights": "..."}' --host 0.0.0.0

It needs NumPy, OpenCV and what the model needs, not the compiled core. The pictures cross the network without encryption, and
whoever reaches the port can ask the model. Where that matters keep the default host and use an SSH tunnel.
"""
from __future__ import annotations

import argparse
import json
import math
import select
import signal
import socket
import struct
import sys
import threading
import time
from collections import deque
from dataclasses import dataclass, field

import cv2
import numpy as np

from realtime.runtime.messages import pack, unpack

from .worker import ModelWorker, SlowModel, WorkerConfig, p50_p95

PORT = 7801
HELLO, ASK, ANSWER, FAILED, ALIVE = range(5)
_HEAD = struct.Struct("<2sBxI")           # "G1", kind, bytes that follow
LARGEST = 64 << 20


def frame(kind: int, payload) -> bytes:
    return _HEAD.pack(b"G1", kind, len(payload)) + bytes(payload)


def packed(meta: dict, array: np.ndarray, quality: int = 0) -> np.ndarray:
    """`quality`: of the JPEG a colour picture is turned into; 0 sends it as it is, like everything else."""
    a = np.asarray(array)
    if quality and a.dtype == np.uint8 and a.ndim == 3 and a.shape[2] == 3:
        return pack({"meta": meta, "jpeg": True}, {"a": cv2.imencode(".jpg", a, [cv2.IMWRITE_JPEG_QUALITY, quality])[1].reshape(-1)})
    return pack({"meta": meta, "jpeg": False}, {"a": a})


def unpacked(payload: np.ndarray) -> tuple[dict, np.ndarray]:
    m, a = unpack(payload)
    return m["meta"], cv2.imdecode(a["a"], cv2.IMREAD_COLOR) if m["jpeg"] else a["a"]


class Stream:
    """Frames over a TCP connection, without waiting for the other end."""

    def __init__(self, sock: socket.socket):
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        sock.setblocking(False)
        self._sock, self._in, self._out = sock, bytearray(), bytearray()
        self.heard = time.monotonic()         # when the last byte came

    def put(self, kind: int, payload=b"") -> None:
        self._out += frame(kind, payload)

    def pump(self, timeout: float) -> list[tuple[int, np.ndarray]]:
        """Waits at most so long for the network, sends what it takes, and returns the frames that are complete."""
        r, w, _ = select.select([self._sock], [self._sock] if self._out else [], [], timeout)
        if w:
            del self._out[:self._sock.send(self._out[:1 << 17])]
        if r:
            data = self._sock.recv(1 << 18)
            if not data:
                raise ConnectionError("the other end has closed the connection")
            self.heard = time.monotonic()
            self._in += data
        out = []
        while len(self._in) >= _HEAD.size:
            magic, kind, n = _HEAD.unpack_from(self._in)
            if magic != b"G1" or n > LARGEST:
                raise ValueError("the other end speaks something else")
            if len(self._in) < _HEAD.size + n:
                break
            out.append((kind, np.frombuffer(bytes(self._in[_HEAD.size:_HEAD.size + n]), np.uint8)))
            del self._in[:_HEAD.size + n]
        return out

    def close(self) -> None:
        self._sock.close()


# ---- on the robot ---------------------------------------------------------------------------------
@dataclass
class RemoteConfig:
    address: str                          # "host:port"
    name: str = "model"
    args: dict = field(default_factory=dict)      # what the model has to know about the robot, for example its camera
    max_age: float = 1.6                  # requests and results older than this are dropped [s], same as WorkerConfig.max_age
    timeout: float = 3.0                  # an answer that takes longer is given up [s]
    silence: float = 1.0                  # without a sign of life for this long the link counts as broken [s]; TCP needs 0.6 s to repeat something twice
    quality: int = 90                     # of the JPEG pictures; 0: uncompressed


class RemoteModel(SlowModel):
    VERSION = 1
    PATIENCE = 2.0                        # looking up the name of the host cannot be interrupted

    def __init__(self, config: RemoteConfig, clock=time.monotonic):
        super().__init__(config, clock)
        host, _, port = config.address.rpartition(":")
        if not host or not port.isdigit():
            raise ValueError(f"{config.address!r} is not host:port")
        self._address = host.strip("[]"), int(port)
        self._waiting = self._answer = None       # (header, array)
        self._way: dict | None = None             # header of the request that is under way
        self._asked = 0.0                         # when it was sent
        self._connected = False
        self.link_ms: deque[float] = deque(maxlen=500)      # from sending a request to its answer, without the time in the host
        self.kb: deque[float] = deque(maxlen=500)           # size of the requests

    def status(self) -> dict:
        return {**super().status(), "address": self.cfg.address, "link_ms_p50_p95": p50_p95(self.link_ms), "kb_p50": (p50_p95(self.kb) or [None])[0]}

    def _put(self, array: np.ndarray, head: dict) -> bool:
        if not self._connected:
            return False
        self._waiting = head, np.array(array)
        return True

    def _take(self) -> tuple[dict, np.ndarray] | None:
        item, self._answer = self._answer, None
        return item

    # ---- thread -------------------------------------------------------------------------------
    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                with socket.create_connection(self._address, 0.5) as sock:      # so that a lost first packet is repeated soon
                    self._talk(Stream(sock))
            except (OSError, ValueError, KeyError, cv2.error) as e:
                self.last_error = f"{type(e).__name__}: {e}"
            with self._lock:
                was, self._connected, self._waiting = self._connected, False, None
            self.restarts += was
            self.state, self._way = "offline", None
            self._stop.wait(0.2)

    def _talk(self, stream: Stream) -> None:
        c = self.cfg
        stream.put(HELLO, json.dumps({"version": self.VERSION, "args": c.args}).encode())
        while not self._stop.is_set():
            for kind, data in stream.pump(0.003):
                self._on(kind, data)
            now = time.monotonic()
            if now - stream.heard > c.silence:
                raise TimeoutError(f"no sign of life for {c.silence} s")
            if self._way is not None and now - self._asked > c.timeout:
                self._way = None
                self.timeouts += 1
            if self._way is None and self.state == "ready":
                with self._lock:
                    item, self._waiting = self._waiting, None
                if item is not None and self._clock() - item[0]["t_obs"] <= c.max_age:
                    self._way, self._asked = item[0], now
                    data = packed({k: item[0][k] for k in ("id", "t_obs", "request")}, item[1], c.quality)
                    self.kb.append(data.nbytes / 1e3)
                    stream.put(ASK, data)

    def _on(self, kind: int, data: np.ndarray) -> None:
        now = time.monotonic()
        if kind == ALIVE:
            m = json.loads(bytes(data))
            if m["version"] != self.VERSION:
                raise ValueError(f"the host has version {m['version']} of this program, the robot {self.VERSION}")
            self.state = m["state"]
            self.last_error = m["error"] or self.last_error
            with self._lock:
                self._connected = True
            return
        m, a = unpacked(data)
        way = self._way
        if way is None or m["id"] != way["id"]:
            return                                # given up long ago
        self._way = None
        if kind == FAILED:
            self.last_error = m["error"]
            self.errors += 1
            return
        self.link_ms.append((now - self._asked - m["host_s"]) * 1e3)
        with self._lock:
            self._answer = {**way, "info": m["info"], "infer_ms": m["infer_ms"], "queue_ms": (self._clock() - way["submitted"]) * 1e3 - m["infer_ms"]}, a


# ---- on the other machine -------------------------------------------------------------------------
class Host:
    """Runs a model for one robot at a time. The newest connection counts, because a robot that has lost the old one calls
    again long before this end can know. The model is loaded when the first robot calls: it may have to know its camera."""

    def __init__(self, factory: str, args: dict | None = None, host: str = "127.0.0.1", port: int = PORT, **worker):
        self.factory, self.args, self._options = factory, args or {}, worker
        self._listener = socket.create_server((host, port))
        self._listener.setblocking(False)
        self.address = self._listener.getsockname()[:2]
        self.worker: ModelWorker | None = None
        self._told: dict = {}                     # what the robot has said about itself
        self._stream: Stream | None = None
        self._asked: tuple | None = None          # id at the robot, number at the worker, time, losses before
        self._beat = 0.0

    def run(self, stop: threading.Event) -> None:
        try:
            while not stop.is_set():
                self.step()
        finally:
            for x in (self._stream, self.worker, self._listener):
                if x is not None:
                    x.close()

    def step(self) -> None:
        if select.select([self._listener], [], [], 0.0 if self._stream else 0.05)[0]:
            sock, peer = self._listener.accept()
            self._drop()
            self._stream = Stream(sock)
            print(f"connected: {peer[0]}", flush=True)
        if self._stream is None:
            return
        try:
            for kind, data in self._stream.pump(0.003):
                self._on(kind, data)
            self._answer(time.monotonic())
        except Exception as e:                    # whatever comes from the network, the next robot must be served
            print(f"connection closed: {type(e).__name__}: {e}", flush=True)
            self._drop()

    def _drop(self) -> None:
        if self._stream is not None:
            self._stream.close()
        self._stream = self._asked = None

    def _on(self, kind: int, data: np.ndarray) -> None:
        if kind == HELLO:
            told = json.loads(bytes(data))["args"]
            if self.worker is not None and told != self._told:
                self.worker.close()
                self.worker = None
            if self.worker is None:
                self._told = told
                # Times come from the clock of the robot, which alone knows how old something is.
                self.worker = ModelWorker(WorkerConfig(f"remote{self.address[1]}", self.factory, {**told, **self.args}, max_age=math.inf, **self._options))
                self.worker.start()
        elif kind == ASK:
            m, a = unpacked(data)
            before = self.worker.lost
            try:
                n = self.worker.submit(a, m["t_obs"], **m["request"])
            except ValueError as e:               # too large
                self._fail(m["id"], str(e))
                return
            self._asked = m["id"], n, time.monotonic(), before

    def _answer(self, now: float) -> None:
        w = self.worker
        r = None if w is None else w.poll()
        if self._asked is not None:
            i, n, since, before = self._asked
            if r is not None and r.seq == n:
                self._asked = None
                self._stream.put(ANSWER, packed({"id": i, "info": r.info, "infer_ms": r.infer_ms, "host_s": now - since}, r.data))
            elif w.lost != before or not n:
                self._asked = None
                self._tell(now)                   # first, or the robot asks at once a model that is being restarted
                self._fail(i, w.last_error or "the model is not running")
        if now - self._beat > 0.1:
            self._tell(now)

    def _tell(self, now: float) -> None:
        self._beat, w = now, self.worker
        self._stream.put(ALIVE, json.dumps({"version": RemoteModel.VERSION, "state": w.state if w else "loading", "error": w.last_error if w else ""}).encode())

    def _fail(self, i: int, error: str) -> None:
        self._stream.put(FAILED, packed({"id": i, "error": error}, np.zeros(0)))


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="realtime.vision.remote", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("factory", help='"package.module:callable", see worker.py')
    ap.add_argument("--args", type=json.loads, default={}, help="keyword arguments of the factory as JSON; they win over those of the robot")
    ap.add_argument("--host", default="127.0.0.1", help="address to listen on; 0.0.0.0 for all")
    ap.add_argument("--port", type=int, default=PORT)
    ap.add_argument("--timeout", type=float, default=10.0, help="an inference that takes longer has hung [s]")
    ap.add_argument("--threads", type=int, default=4)
    a = ap.parse_args(argv)
    stop = threading.Event()
    for s in (signal.SIGINT, signal.SIGTERM):
        signal.signal(s, lambda *_: stop.set())
    h = Host(a.factory, a.args, a.host, a.port, timeout=a.timeout, start_timeout=600.0, threads=a.threads)
    print(f"{a.factory} on {h.address[0]}:{h.address[1]}", flush=True)
    h.run(stop)
    return 0


if __name__ == "__main__":
    sys.exit(main())
