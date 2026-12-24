"""Models on another machine. The network is the loopback device, with a relay in between that delays, slows down and drops out."""
import json
import math
import os
import signal
import socket
import subprocess
import sys
import threading
import time
from types import SimpleNamespace

import numpy as np
import pytest

from realtime.simulation.network import Relay
from realtime.vision.open_vocabulary import RemoteDetector
from realtime.vision.remote import ALIVE, ASK, FAILED, Host, RemoteConfig, RemoteModel, packed, unpacked
from realtime.vision.worker import ROOT

FAKE = "realtime.vision.worker:fake_model"


@pytest.fixture
def host():
    """Starts hosts that run in a thread of this process. Their models have processes of their own."""
    stop, threads, hosts = threading.Event(), [], []

    def start(factory=FAKE, args=None, **worker) -> Host:
        options = dict(input_bytes=1 << 20, output_bytes=1 << 16, timeout=1.0, start_timeout=30.0, restart_delay=0.05)
        h = Host(factory, args, port=0, **{**options, **worker})
        hosts.append(h)
        threads.append(threading.Thread(target=h.run, args=(stop,), daemon=True))
        threads[-1].start()
        return h
    yield start
    stop.set()
    for t in threads:
        t.join(10)
        assert not t.is_alive()


def remote(address, **kw) -> RemoteModel:
    host, port = address
    return RemoteModel(RemoteConfig(f"{host}:{port}", **{**dict(max_age=5.0, timeout=2.0, silence=0.5), **kw}))


def until(condition, seconds=30.0):
    end = time.monotonic() + seconds
    while not (x := condition()):
        assert time.monotonic() < end, "too late"
        time.sleep(0.002)
    return x


def ask(m, value=1, **header):
    """One request, repeated while the model or the link are not ready."""
    until(lambda: m.submit(np.full((48, 64, 3), value, np.uint8), time.monotonic(), **header))
    return until(m.poll)


def test_pictures_are_compressed_and_everything_else_is_not():
    v, u = np.mgrid[0:240, 0:320]
    picture = np.stack([u * 0.7, v, (u + v) * 0.4], -1).astype(np.uint8)
    b = packed({"id": 3, "words": ["Tür"]}, picture, 90)
    meta, back = unpacked(b)
    assert b.nbytes < picture.nbytes / 10 and meta == {"id": 3, "words": ["Tür"]}
    assert back.shape == picture.shape and np.abs(back.astype(int) - picture).max() < 12
    np.testing.assert_array_equal(unpacked(packed({}, picture, 0))[1], picture)
    numbers = np.random.default_rng(0).normal(size=(7, 3)).astype(np.float32)
    np.testing.assert_array_equal(unpacked(packed({}, numbers, 90))[1], numbers)


def test_it_answers_like_a_model_in_the_next_process(host):
    h = host(args={"delay": 0.05})
    with remote(h.address) as m:
        assert m.wait_ready(30)
        t, T = time.monotonic(), np.arange(16.0).reshape(4, 4)
        assert m.submit(np.full((48, 64, 3), 77, np.uint8), t, T, n=4, goal_id=9)
        r = until(m.poll)
        assert abs(r.data[0] - 77) < 1.5 and r.info["n"] == 4 and r.t_obs == t and r.request["goal_id"] == 9
        assert np.allclose(np.reshape(r.request["T_odom_body"], (4, 4)), T)
        assert 45 < r.infer_ms < 1000 and r.queue_ms > 0 and 0.05 < r.age < 5
        s = m.status()
        assert s["state"] == "ready" and s["results"] == s["submitted"] == 1 and s["link_ms_p50_p95"][0] > 0 and 0 < s["kb_p50"] < 5
    assert m.state == "stopped"


def test_the_robot_tells_the_model_what_it_needs_to_know_and_the_host_has_the_last_word(host):
    h = host(args={"delay": 0.0})
    with remote(h.address, args={"delay": 9.0, "raise_on": 2}) as m:
        assert ask(m, n=1).infer_ms < 500
        first = h.worker
        ask(m, n=1)
    with remote(h.address, args={"delay": 9.0, "raise_on": 2}) as m:         # the robot has been restarted: the loaded model stays
        ask(m, n=1)
        assert h.worker is first
    with remote(h.address, args={"raise_on": 3}) as m:                       # it has another camera now
        assert ask(m, n=2).info["n"] == 2 and h.worker is not first


def test_the_newest_picture_is_next(host):
    h = host(args={"delay": 0.15})
    with remote(h.address) as m:
        ask(m, n=0)
        t = time.monotonic()
        for n in range(1, 11):
            assert m.submit(np.zeros((8, 8, 3), np.uint8), t + n * 1e-3, n=n)
            time.sleep(0.01)
        seen = [until(m.poll).info["n"]]
        while seen[-1] != 10:
            seen.append(until(m.poll).info["n"])
        assert len(seen) <= 4


def test_a_link_that_falls_silent_costs_one_answer_and_no_model(host):
    h = host(args={"delay": 0.2})
    with Relay(h.address) as wifi, remote(wifi.address) as m:
        ask(m, n=1)
        pid, answers = h.worker.status()["pid"], m.results
        assert m.submit(np.zeros((48, 64, 3), np.uint8), time.monotonic(), n=2)
        time.sleep(0.05)
        wifi.down = True
        slowest, begin = 0.0, time.monotonic()
        while time.monotonic() - begin < 1.5:
            a = time.perf_counter()
            m.poll()
            m.submit(np.zeros((480, 640, 3), np.uint8), time.monotonic(), n=3)
            slowest = max(slowest, time.perf_counter() - a)
            time.sleep(0.005)
        assert m.state == "offline" and m.lost >= 1 and m.results == answers and slowest < 0.25
        assert not m.submit(np.zeros((48, 64, 3), np.uint8), time.monotonic()) and "sign of life" in m.status()["last_error"]
        wifi.down, begin = False, time.monotonic()
        assert ask(m, n=4).info["n"] == 4 and time.monotonic() - begin < 3.0
        assert h.worker.status()["pid"] == pid


def test_a_slow_link_is_not_a_silent_one(host):
    """A big picture takes longer than `silence`. The signs of life go the other way."""
    h = host()
    noise = np.random.default_rng(1).integers(0, 255, (240, 320, 3), np.uint8)
    with Relay(h.address, delay=0.05, rate=60e3) as wifi, remote(wifi.address, timeout=10.0) as m:
        assert m.wait_ready(30)
        m.submit(noise, time.monotonic(), n=1)
        r = until(m.poll)
        s = m.status()
        assert s["kb_p50"] > 40 and s["link_ms_p50_p95"][0] > 600 and s["restarts"] == 0 and r.age > 0.6


def test_the_host_gives_up_a_dead_connection_for_a_new_one(host):
    """After a radio hole the host still believes in the old connection."""
    h = host()
    with socket.create_connection(h.address), remote(h.address) as m:
        ask(m)
        with remote(h.address) as other:
            ask(other)


def test_errors_of_the_model_arrive_at_once(host):
    h = host(args={"raise_on": 2, "crash_on": 3})
    with remote(h.address, timeout=20.0) as m:
        ask(m, n=1)
        for n, words in ((2, "bad input"), (3, "exited with code")):
            before, begin = m.lost, time.monotonic()
            until(lambda: m.submit(np.zeros((8, 8, 3), np.uint8), time.monotonic(), n=n))
            until(lambda: m.lost > before, 10)
            assert words in m.last_error and time.monotonic() - begin < 5
            assert ask(m, n=1).info["n"] == 1


def test_with_the_failure_the_robot_learns_that_the_model_is_being_restarted():
    """Otherwise it asks again at once, and that request is lost too."""
    h, sent, now = Host(FAKE, port=0), [], time.monotonic()
    h._stream = SimpleNamespace(put=lambda kind, payload=b"": sent.append((kind, payload)), close=lambda: None)
    h.worker = SimpleNamespace(state="ready", lost=0, last_error="", poll=lambda: None, submit=lambda *_, **__: 1, close=lambda: None)
    h._answer(now)
    h._on(ASK, packed({"id": 7, "t_obs": now, "request": {}}, np.zeros(1)))
    h.worker.lost, h.worker.state, h.worker.last_error = 1, "restarting", "exited with code -11"
    h._answer(now + 0.01)
    h._listener.close()
    (a, state), (b, failure) = sent[-2:]
    assert (a, b) == (ALIVE, FAILED) and json.loads(bytes(state))["state"] == "restarting" and unpacked(failure)[0]["error"] == "exited with code -11"


def test_an_answer_that_takes_too_long_is_given_up(host):
    h = host(args={"delay": 0.6}, timeout=5.0)
    with remote(h.address, timeout=0.3) as m:
        assert m.wait_ready(30) and m.submit(np.zeros((8, 8, 3), np.uint8), time.monotonic(), n=1)
        until(lambda: m.timeouts, 5)
        time.sleep(0.6)
        assert m.poll() is None and m.state == "ready"                       # it did arrive, for a question nobody asks any more


def test_old_answers_are_dropped(host):
    h = host(args={"delay": 0.3})
    with remote(h.address, max_age=0.2) as m:
        assert m.wait_ready(30) and m.submit(np.zeros((8, 8, 3), np.uint8), time.monotonic(), n=1)
        until(lambda: m.poll() is None and m.expired, 10)


@pytest.mark.parametrize("junk", [b"GET / HTTP/1.1\r\nHost: gpu\r\n\r\n", b"G1", b"G1\x02\x00" + (1 << 31).to_bytes(4, "little"), None])
def test_strangers_do_not_stop_the_host(host, junk):
    h = host()
    with socket.create_connection(h.address) as s:
        if junk is None:                                                    # the right form with nonsense in it
            from realtime.vision.remote import ASK, HELLO, frame

            junk = frame(HELLO, b"{") + frame(ASK, bytes(7))
        s.sendall(junk)
        time.sleep(0.1)
    with remote(h.address) as m:
        assert ask(m, n=5).info["n"] == 5


def test_another_version_is_reported(host):
    m = remote(host().address)
    m.VERSION = 99
    with m:
        until(lambda: "version" in m.last_error, 5)
        assert not m.submit(np.zeros((8, 8, 3), np.uint8), time.monotonic())


def test_nobody_listens():
    with socket.create_server(("127.0.0.1", 0)) as s:
        address = s.getsockname()[:2]
    with remote(address) as m:
        until(lambda: m.state == "offline" and "refused" in m.last_error, 5)
        assert not m.submit(np.zeros((8, 8, 3), np.uint8), time.monotonic()) and m.poll() is None


def test_closing_does_not_wait_for_a_name_server(monkeypatch):
    """Looking up the name of the host can take half a minute when the network is gone."""
    begun, end = threading.Event(), threading.Event()

    def name_server(*_):
        begun.set()
        end.wait(20.0)
        raise OSError("Temporary failure in name resolution")
    monkeypatch.setattr("realtime.vision.remote.socket.create_connection", name_server)
    m = RemoteModel(RemoteConfig("gpu.local:7801"))
    try:
        m.start()
        assert begun.wait(5.0)
        start = time.monotonic()
        m.close()
        assert time.monotonic() - start < 3.0 and m.state == "stopped"
    finally:
        end.set()


def test_an_address_needs_a_port():
    with pytest.raises(ValueError, match="host:port"):
        RemoteModel(RemoteConfig("192.168.1.5"))


def test_the_detector_can_be_on_another_machine_and_forgets_a_picture_that_is_lost(host):
    h = host("realtime.simulation.detector:ColorModel", {"scene": "office", "delay": 0.2})
    with Relay(h.address) as wifi:
        d = RemoteDetector(remote(wifi.address, max_age=20.0, timeout=20.0))
        try:
            until(lambda: not d.busy)
            picture = np.zeros((240, 320, 3), np.uint8)
            assert d.submit(picture, time.monotonic(), ["extinguisher"]) and d.busy
            assert set(until(d.poll)[2]) == {"extinguisher"} and not d.busy
            assert d.submit(picture, time.monotonic(), [])
            wifi.down = True
            time.sleep(1.0)
            assert d.busy                                                   # offline
            wifi.down, begin = False, time.monotonic()
            until(lambda: not d.busy, 10)
            assert time.monotonic() - begin < 5 and d.poll() is None
        finally:
            d.close()


def test_the_other_machine_needs_no_compiled_core():
    code = f"""import importlib, sys
sys.path.insert(0, {ROOT!r})
for name in "realtime._core", "scipy", "mujoco", "websockets":
    sys.modules[name] = None                                                  # not installed there
for name in "remote", "lingbot_local", "open_vocabulary":
    importlib.import_module("realtime.vision." + name)"""
    subprocess.run([sys.executable, "-I", "-c", code], check=True, timeout=60)


def test_the_program_for_the_other_machine():
    p = subprocess.Popen([sys.executable, "-I", "-c", f"import sys; sys.path.insert(0, {ROOT!r}); from realtime.vision.remote import main; main(sys.argv[1:])",
                          FAKE, "--args", json.dumps({"delay": 0.01}), "--port", "0"], stdout=subprocess.PIPE, text=True)
    try:
        line = p.stdout.readline()
        address = line.split()[-1]
        assert address.startswith("127.0.0.1:")                              # nobody else can connect unless it is told so
        with remote(tuple(address.split(":"))) as m:
            assert ask(m, n=1).info["n"] == 1
        p.send_signal(signal.SIGTERM)
        assert p.wait(10) == 0
        assert not [f for f in os.listdir("/dev/shm") if f.startswith("g1rt_model_") and f"_{p.pid}_" in f]
    finally:
        p.kill()


def test_the_relay_is_a_radio_link():
    def echo():
        s, _ = listener.accept()
        with s:
            while data := s.recv(1 << 16):
                s.sendall(data)
    with socket.create_server(("127.0.0.1", 0)) as listener:
        threading.Thread(target=echo, daemon=True).start()
        with Relay(listener.getsockname()[:2], delay=0.05, rate=1e6) as r, socket.create_connection(r.address) as s:
            s.settimeout(5)
            begin = time.monotonic()
            s.sendall(b"x")
            assert s.recv(1) == b"x" and 0.1 <= time.monotonic() - begin < 1.0
            begin, n = time.monotonic(), 0
            s.sendall(bytes(200_000))
            while n < 200_000:
                n += len(s.recv(1 << 16))
            assert 0.3 <= time.monotonic() - begin < 2.0                      # 0.2 s for the bytes and 0.1 s of delay
            r.down = True
            s.sendall(b"y")
            s.settimeout(0.3)
            with pytest.raises(TimeoutError):
                s.recv(1)
            r.down = False
            s.settimeout(5)
            assert s.recv(1) == b"y"
    assert math.isinf(Relay(("127.0.0.1", 9)).rate)
