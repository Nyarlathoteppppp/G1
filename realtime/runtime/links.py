"""Connections between processes that start, stop and restart independently."""
from __future__ import annotations

import fcntl
import json
import os
import socket
import time

import numpy as np

from .channels import SharedLatest, SharedRing
from .contract import PREFIX, ring, slot


class Lock:
    """Exclusive right to something for the life of a process. A second one of the same kind would replace the channels of the
    first and remove them when it ends, and two that are allowed to move the robot would both command it."""

    def __init__(self, name: str):
        self.path = f"/dev/shm/{name}.lock"
        while True:
            try:
                self._file = os.fdopen(os.open(self.path, os.O_CREAT | os.O_RDWR, 0o666), "r+")
                fcntl.flock(self._file, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except OSError as e:
                raise SystemExit(f"another process is running that holds {self.path}, or it is not accessible: {e}") from None
            try:
                if os.stat(self.path).st_ino == os.fstat(self._file.fileno()).st_ino:
                    return
            except FileNotFoundError:
                pass
            self._file.close()                       # the one before has just removed it

    def close(self) -> None:
        if not self._file.closed:
            os.unlink(self.path)
            self._file.close()


class Link:
    """Reader side of a channel. The writer may start later, disappear or come back with a new segment; until then
    there is simply nothing to read."""

    def __init__(self, name: str, kind: str = "slot", prefix: str = PREFIX, check: float = 0.5):
        self.name, self._open, self.check = name, ring if kind == "ring" else slot, check
        self.prefix, self._path = prefix, f"/dev/shm/{prefix}{name}"
        self.channel: SharedLatest | SharedRing | None = None
        self.attached = 0
        self._inode, self._next = None, -np.inf

    def poll(self) -> SharedLatest | SharedRing | None:
        now = time.monotonic()
        if now >= self._next:
            self._next = now + self.check
            try:
                inode = os.stat(self._path).st_ino
            except FileNotFoundError:
                inode = None
            if inode != self._inode or self.channel is None:
                self.close()
                try:
                    if inode is not None:
                        self.channel, self._inode = self._open(self.name, prefix=self.prefix), inode
                        self.attached += 1
                except (OSError, ValueError):    # just deleted, or created but not sized yet
                    pass
        return self.channel

    def read(self):
        c = self.poll()
        return None if c is None else c.read()

    def age(self) -> float:
        c = self.poll()
        return np.inf if c is None else c.age()

    def close(self) -> None:
        if self.channel is not None:
            self.channel.close()
        self.channel = self._inode = None


class Inbox:
    """Requests of an operator or of another program, as JSON datagrams on a Unix socket only this user can open.
    It is the first thing a process creates, because there can be only one at a time under this name.

    A request that `ask` has given up on is not carried out later, when nobody expects the robot to move any more."""

    STOPPING = ("cancel", "disarm")                  # except these: to stop is never too late

    def __init__(self, name: str, prefix: str = PREFIX):
        self.path = f"/dev/shm/{prefix}{name}.sock"
        self._lock = Lock(prefix + name)
        try:
            os.unlink(self.path)
        except FileNotFoundError:
            pass
        self._socket = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        self._socket.setblocking(False)
        old = os.umask(0o177)
        try:
            self._socket.bind(self.path)
        finally:
            os.umask(old)

    def poll(self) -> list[dict]:
        out = []
        while True:
            try:
                data, sender = self._socket.recvfrom(65536)
            except (BlockingIOError, InterruptedError):
                return out
            try:
                m = json.loads(data)
                late = time.monotonic() > float(m.pop("until", np.inf))
            except (ValueError, TypeError, AttributeError):
                continue
            if not late or m.get("do") in self.STOPPING:
                m["_sender"] = sender
                out.append(m)

    def reply(self, message: dict, answer: dict) -> None:
        if message.get("_sender"):
            try:
                self._socket.sendto(json.dumps(answer, ensure_ascii=False).encode(), message["_sender"])
            except OSError:
                pass                             # the asking program has gone

    def close(self) -> None:
        self._socket.close()
        try:
            os.unlink(self.path)
        except FileNotFoundError:
            pass
        self._lock.close()


def ask(name: str, message: dict, timeout: float = 2.0, prefix: str = PREFIX) -> dict:
    """Sends a request to an `Inbox` and waits for the answer."""
    own = f"/dev/shm/{prefix}ask_{os.getpid()}_{time.monotonic_ns()}.sock"
    with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as s:
        s.bind(own)
        try:
            s.settimeout(timeout)
            message = {**message, "until": time.monotonic() + timeout}         # one clock for all processes of a computer
            s.sendto(json.dumps(message, ensure_ascii=False).encode(), f"/dev/shm/{prefix}{name}.sock")
            return json.loads(s.recv(65536))
        finally:
            os.unlink(own)
