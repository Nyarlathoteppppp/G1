"""Runs a slow model in its own process without ever blocking the process that uses it. `remote.py` does the same with a
model on another machine.

Requests and results are latest-only shared-memory slots, so the model always works on the newest input. The parent
watches the child from a thread: a call that takes too long, a failed start or a crash ends in SIGKILL and a restart
with growing delay. Nothing the child does can make `submit()` or `poll()` wait.

A model is given by a factory named "package.module:callable". Called with the JSON arguments of the
configuration, it returns `model(array, header) -> (array, dict)`. The child may use a different interpreter, for
example one with PyTorch, because both sides share only `channels.py`.
"""
from __future__ import annotations

import importlib
import json
import os
import signal
import subprocess
import sys
import threading
import time
from collections import deque
from dataclasses import asdict, dataclass, field
from pathlib import Path

import numpy as np

from realtime.runtime.channels import SharedLatest

ROOT = str(Path(__file__).resolve().parents[2])


@dataclass
class WorkerConfig:
    name: str
    factory: str                          # "package.module:callable"
    args: dict = field(default_factory=dict)   # JSON-serialisable keyword arguments of the factory
    python: str = sys.executable
    input_bytes: int = 1920 * 1080 * 3
    output_bytes: int = 1 << 20
    timeout: float = 3.0                  # longest accepted inference [s]
    start_timeout: float = 120.0          # loading and warm-up [s]
    max_age: float = 1.6                  # requests and results older than this are dropped [s], same as ReanchorConfig.max_age
    restart_delay: float = 0.5            # doubled after every failure without a result in between
    restart_delay_max: float = 30.0
    max_errors: int = 3                   # consecutive exceptions of the model before the process is replaced
    nice: int = 5                         # the control processes come first
    threads: int = 2


@dataclass
class ModelResult:
    data: np.ndarray
    t_obs: float
    request: dict                         # header given to submit(), includes the observation pose
    info: dict                            # second return value of the model
    infer_ms: float
    queue_ms: float                       # submit to start of inference
    age: float                            # seconds since t_obs when it was polled
    seq: int


class SlowModel:
    """What the user of a slow model sees, whether it runs in another process (`ModelWorker`) or on another machine
    (`remote.RemoteModel`). None of these calls waits for the model. States: loading, ready, restarting, offline, stopped."""

    PATIENCE: float | None = None         # so long `close` waits for the thread [s]; None: until it has cleaned up

    def __init__(self, config, clock=time.monotonic):
        self.cfg, self._clock = config, clock
        self.state = "stopped"
        self.restarts = self.timeouts = self.expired = self.errors = self.results = self.submitted = 0
        self.last_error = ""
        self.infer_ms: deque[float] = deque(maxlen=500)
        self._lock = threading.Lock()
        self._seq = 0
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    def __enter__(self) -> "SlowModel":
        self.start()
        return self

    def __exit__(self, *_) -> None:
        self.close()

    def start(self) -> None:
        if self._thread is None:
            self._stop.clear()
            self._thread = threading.Thread(target=self._run, name=f"watch-{self.cfg.name}", daemon=True)
            self.state = "loading"
            self._thread.start()

    def close(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(self.PATIENCE)
            self._thread = None
        self.state = "stopped"

    @property
    def lost(self) -> int:
        """Increases when a request will never be answered."""
        return self.errors + self.restarts + self.timeouts

    def submit(self, array: np.ndarray, t_obs: float, T_odom_body: np.ndarray | None = None, **header) -> int:
        """Replaces the waiting request. Returns its number, or 0 when nobody is there to take it. `header` must be small and
        JSON-serialisable."""
        if T_odom_body is not None:
            header["T_odom_body"] = np.asarray(T_odom_body, float).ravel().tolist()
        with self._lock:
            if not self._put(array, dict(id=self._seq + 1, t_obs=float(t_obs), submitted=self._clock(), request=header)):
                return 0
            self._seq += 1
            self.submitted += 1
            return self._seq

    def poll(self) -> ModelResult | None:
        """Newest result that has not been returned yet and is young enough to be useful."""
        with self._lock:
            item = self._take()
        if item is None:
            return None
        h, data = item
        self.results += 1
        self.infer_ms.append(h["infer_ms"])
        age = self._clock() - h["t_obs"]
        if age > self.cfg.max_age:
            self.expired += 1
            return None
        return ModelResult(data, h["t_obs"], h["request"], h["info"], h["infer_ms"], h["queue_ms"], age, h["id"])

    def wait_ready(self, timeout: float) -> bool:
        end = time.monotonic() + timeout
        while self.state != "ready" and time.monotonic() < end and not self._stop.is_set():
            time.sleep(0.01)
        return self.state == "ready"

    def status(self) -> dict:
        return {"state": self.state, "submitted": self.submitted, "results": self.results, "expired": self.expired, "restarts": self.restarts,
                "timeouts": self.timeouts, "errors": self.errors, "last_error": self.last_error, "infer_ms_p50_p95": p50_p95(self.infer_ms)}

    # ---- the way to the model; the first two are called with the lock held ----------------------
    def _put(self, array: np.ndarray, head: dict) -> bool:
        raise NotImplementedError

    def _take(self) -> tuple[dict, np.ndarray] | None:
        raise NotImplementedError

    def _run(self) -> None:
        """Thread that keeps the model available until `_stop` is set."""
        raise NotImplementedError


def p50_p95(values) -> list[float] | None:
    return [round(float(v), 1) for v in np.percentile(np.array(values), [50, 95])] if values else None


class ModelWorker(SlowModel):
    """The model in a process of its own on this computer."""

    def __init__(self, config: WorkerConfig, clock=time.monotonic):
        super().__init__(config, clock)
        self.crashes = 0
        self._proc: subprocess.Popen | None = None
        self._in = self._out = self._status = None
        self._generation = self._failures = 0

    def _put(self, array: np.ndarray, head: dict) -> bool:
        if self._in is None:
            return False
        self._in.write(array, **head)
        return True

    def _take(self) -> tuple[dict, np.ndarray] | None:
        return self._out.read() if self._out is not None else None

    def status(self) -> dict:
        return {**super().status(), "crashes": self.crashes, "pid": self._proc.pid if self._proc else None}

    # ---- supervision, runs in its own thread ----------------------------------------------------
    def _spawn(self) -> None:
        """Every generation gets new shared memory, so a child killed in the middle of a write leaves nothing behind."""
        c = self.cfg
        self._generation += 1
        base = f"g1rt_model_{c.name}_{os.getpid()}_{self._generation}"
        slots = []
        spec = {"base": base, "parent": os.getpid(), "config": asdict(c)}
        env = dict(os.environ, OMP_NUM_THREADS=str(c.threads), PYTHONUNBUFFERED="1")
        code = f"import sys; sys.path.insert(0, {ROOT!r}); from realtime.vision.worker import child; child(sys.argv[1])"
        self._proc = None
        try:
            for s, n in (("_in", c.input_bytes), ("_out", c.output_bytes), ("_status", 16)):
                slots.append(SharedLatest(base + s, n, True))
            self._proc = subprocess.Popen([c.python, "-I", "-c", code, json.dumps(spec)], env=env, stdin=subprocess.DEVNULL)
        except (OSError, ValueError) as e:      # no such interpreter, or /dev/shm is full: the watchdog has to survive and retry
            for s in slots:
                s.close()
            self.last_error = str(e)
            return
        with self._lock:
            self._in, self._out, self._status = slots
        self.state = "loading"

    def _discard(self) -> None:
        if self._proc is not None:
            if self._proc.poll() is None:
                self._proc.send_signal(signal.SIGKILL)   # a hung native call ignores everything else
            self._proc.wait()
        with self._lock:
            slots, self._in, self._out, self._status = (self._in, self._out, self._status), None, None, None
        for s in slots:
            if s is not None:
                s.close()

    def _failed(self) -> str | None:
        """Reason to replace the child, or None. The child stamps its state with the same monotonic clock."""
        if self._proc is None:
            return f"could not be started ({self.last_error})"
        now, code = time.monotonic(), self._proc.poll()
        item = self._status.read(only_new=False)
        s = item[0] if item is not None else None
        if s is not None:
            self.errors = self._errors_before + s["errors"]
            self.last_error = s["error"] or self.last_error
            if s["done"] > 0:
                self._failures = 0
        if code is not None:
            self.crashes += 1
            return f"exited with code {code}"
        if s is None:
            if self.state == "ready":
                return None                     # the reader was overtaken by the writer, look again
            if now - self._started > self.cfg.start_timeout:
                self.timeouts += 1
                return "did not finish loading"
            return None
        if self.state == "loading":
            self.state = "ready"
        if s["busy"] and now - s["since"] > self.cfg.timeout:
            self.timeouts += 1
            return f"inference took longer than {self.cfg.timeout} s"
        if s["consecutive"] >= self.cfg.max_errors:
            return f"{s['consecutive']} errors in a row"
        return None

    def _run(self) -> None:
        c = self.cfg
        while not self._stop.is_set():
            self._errors_before, self._started = self.errors, time.monotonic()
            self._spawn()
            why = None
            while why is None and not self._stop.wait(0.02):
                why = self._failed()
            self._discard()
            if self._stop.is_set():
                break
            self.last_error = f"{why}: {self.last_error}" if self.last_error and "errors in a row" in why else why
            self.state = "restarting"
            self._stop.wait(min(c.restart_delay * 2 ** self._failures, c.restart_delay_max))
            self._failures += 1
            self.restarts += 1


def child(spec_json: str) -> None:
    """Entry point of the model process."""
    spec = json.loads(spec_json)
    c = WorkerConfig(**spec["config"])

    def follow_parent():
        while os.getppid() == spec["parent"]:
            time.sleep(0.5)
        for s in ("_in", "_out", "_status"):   # a killed parent could not remove its shared memory
            try:
                os.unlink("/dev/shm/" + spec["base"] + s)
            except FileNotFoundError:
                pass
        os._exit(3)
    threading.Thread(target=follow_parent, daemon=True).start()
    try:
        os.nice(c.nice)
    except OSError:
        pass
    requests, results, status = (SharedLatest(spec["base"] + s, n) for s, n in (("_in", c.input_bytes), ("_out", c.output_bytes), ("_status", 16)))
    module, _, name = c.factory.partition(":")
    model = getattr(importlib.import_module(module), name)(**c.args)

    done = errors = consecutive = 0
    error = ""

    def report(busy: bool) -> None:
        status.write(np.zeros(0), busy=busy, since=time.monotonic(), done=done, errors=errors, consecutive=consecutive, error=error[:300])

    report(False)
    while True:
        item = requests.read()
        if item is None:
            time.sleep(0.001)
            continue
        h, array = item
        start = time.monotonic()
        if start - h["t_obs"] > c.max_age:
            continue
        report(True)
        try:
            out, info = model(array, {**h["request"], "t_obs": h["t_obs"]})
            end = time.monotonic()
            results.write(np.asarray(out), id=h["id"], t_obs=h["t_obs"], request=h["request"], info=info, infer_ms=(end - start) * 1e3,
                          queue_ms=(start - h["submitted"]) * 1e3)
            done, consecutive = done + 1, 0
        except Exception as e:  # noqa: BLE001 - the model is foreign code, the parent decides what to do
            errors, consecutive, error = errors + 1, consecutive + 1, f"{type(e).__name__}: {e}"
        report(False)


# ---- stand-in models for tests and dry runs --------------------------------------------------------
def fake_model(delay: float = 0.0, hang_on: int = -1, crash_on: int = -1, raise_on: int = -1, load: float = 0.0):
    """Echoes the mean of the input. The request field `n` selects the call that hangs, dies or raises."""
    time.sleep(load)

    def run(a: np.ndarray, h: dict) -> tuple[np.ndarray, dict]:
        n = h.get("n", 0)
        if n == hang_on:
            time.sleep(1e6)
        if n == crash_on:
            os.kill(os.getpid(), signal.SIGSEGV)
        if n == raise_on:
            raise ValueError("bad input")
        time.sleep(delay)
        return np.array([float(a.mean())]), {"n": n}
    return run
