"""A radio link for tests and measurements on one computer.

It works on the bytes of a TCP connection, so it shows what the two programs notice of a slow or interrupted link: delay,
throughput and silence. Lost packets, which TCP repeats by itself, only appear as more delay.
"""
from __future__ import annotations

import math
import select
import socket
import threading
import time
from collections import deque


class _Way:
    """One direction of a connection."""

    def __init__(self, to: socket.socket):
        self.to, self.queue, self.free = to, deque(), 0.0      # (due, bytes), and when the link has sent all of them


class Relay:
    """Every byte arrives `delay` seconds later [s], and not more than `rate` bytes per second pass in one direction. While the
    link is `down` nothing passes and nobody is told, which is how a Wi-Fi drops out."""

    def __init__(self, target: tuple[str, int], delay: float = 0.0, rate: float = math.inf):
        self.target, self.delay, self.rate, self.down = tuple(target), delay, rate, False
        self._listener = socket.create_server(("127.0.0.1", 0))
        self.address = self._listener.getsockname()[:2]
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="relay", daemon=True)

    def __enter__(self) -> "Relay":
        self._thread.start()
        return self

    def __exit__(self, *_) -> None:
        self._stop.set()
        self._thread.join()
        self._listener.close()

    def _run(self) -> None:
        ways: dict[socket.socket, _Way] = {}

        def close(s: socket.socket) -> None:
            for x in (s, ways[s].to):
                ways.pop(x, None)
                x.close()

        while not self._stop.is_set():
            if self.down:
                time.sleep(0.002)
                continue
            for s in select.select([self._listener, *ways], [], [], 0.002)[0]:
                if s is self._listener:
                    a = s.accept()[0]
                    try:
                        b = socket.create_connection(self.target, 1.0)
                    except OSError:
                        a.close()
                        continue
                    for x, y in ((a, b), (b, a)):
                        x.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                        ways[x] = _Way(y)
                elif s in ways:
                    try:
                        data = s.recv(1 << 14)
                    except OSError:
                        data = b""
                    w = ways[s]
                    w.free = max(w.free, time.monotonic()) + len(data) / self.rate
                    w.queue.append((w.free + self.delay, data))
            now = time.monotonic()
            for s, w in list(ways.items()):
                while s in ways and w.queue and w.queue[0][0] <= now:
                    data = w.queue.popleft()[1]
                    try:
                        if not data:
                            raise ConnectionError("closed by one end")
                        w.to.sendall(data)
                    except OSError:
                        close(s)
        for s in list(ways):
            if s in ways:
                close(s)
