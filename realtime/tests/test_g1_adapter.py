"""G1 adapter: decoding, clock, permission gate, limits, sender thread, and the DDS loop against the mock robot.

The DDS part needs CycloneDDS 0.10.x and unitree_sdk2py. It uses this interpreter or the one named in
G1_DDS_PYTHON, and is skipped when neither has them.
"""
from __future__ import annotations

import importlib.metadata
import json
import os
import re
import signal
import socket
import subprocess
import sys
import threading
import time
from pathlib import Path

import numpy as np
import pytest

from realtime.config import g1
from realtime.g1_adapter import dds
from realtime.g1_adapter import messages as M
from realtime.g1_adapter.__main__ import Adapter, CommandInput, poll_fsm
from realtime.g1_adapter.dds import require_cyclonedds
from realtime.g1_adapter.dds_source import HostClock, SensorHub
from realtime.g1_adapter.motion import (CONFIRM_PHRASE, CONFIRM_VARIABLE, DdsSportPort, LimitConfig, Limiter, MotionGate, Permit, SinkConfig,
                                        SportSink, make_permit)
from realtime.g1_adapter.probe import Survey, report, timing
from realtime.runtime import contract
from realtime.runtime.contract import RobotState
from realtime.runtime.links import Lock
from realtime.runtime.processes import Control, ControlConfig


# ---- messages --------------------------------------------------------------------------------------
def cloud_points(n=2000, dtype=M.FACTORY_POINT, scale=1e9):
    p = np.zeros(n, dtype)
    p["x"], p["y"], p["z"] = 2.0, np.linspace(-1, 1, n), -0.5
    p[[k for k in ("time", "timestamp") if k in dtype.names][0]] = np.linspace(0, 0.0999, n) * scale
    return p


def test_cloud_units_and_filtering():
    p = cloud_points()
    p["x"][0] = p["y"][0] = p["z"][0] = 0       # missing return
    p["y"][1], p["z"][2] = np.nan, np.inf
    p["time"][3] = -1
    c = M.decode_cloud(M.encode_cloud(1234.5, p))
    assert (c.total, c.dropped, len(c.xyz)) == (2000, 4, 1996)
    assert c.t0 == pytest.approx(1234.5) and c.t_end == pytest.approx(1234.5999, abs=1e-6)
    assert c.xyz.dtype == c.rel_time.dtype == np.float32 and c.frame_id == "livox_frame"
    assert np.allclose(c.xyz[-1], [2, 1, -0.5])


def test_cloud_layout_comes_from_the_field_list():
    other = np.dtype([("tag", "u1"), ("z", "<f4"), ("timestamp", "<f8"), ("y", "<f4"), ("x", "<f4")])
    p = cloud_points(dtype=other)
    p["tag"][:7] = 0x04                         # glued points
    c = M.decode_cloud(M.encode_cloud(1.0, p), M.CloudConfig(time_field="timestamp"))
    assert c.dropped == 7 and np.allclose(c.xyz[0, [0, 2]], [2, -0.5])


@pytest.mark.parametrize("damage", ["zeros", "nan", "seconds", "microseconds", "constant_time", "truncated", "row_step", "no_time", "empty", "garbage"])
def test_bad_clouds_are_rejected(damage):
    p = cloud_points()
    if damage == "zeros":
        p["x"] = p["y"] = p["z"] = 0
    elif damage == "nan":
        p["x"] = np.nan
    elif damage == "seconds":
        p = cloud_points(scale=1.0)
    elif damage == "microseconds":
        p = cloud_points(scale=1e6)
    elif damage == "constant_time":
        p["time"] = 0
    elif damage == "no_time":
        p = p[["x", "y", "z", "intensity"]].astype([(k, "<f4") for k in ("x", "y", "z", "intensity")])
    elif damage == "empty":
        p = p[:0]
    data = M.encode_cloud(1.0, p)
    if damage == "truncated":
        data = data[:-5000]
    elif damage == "row_step":
        data = data[:184] + (999).to_bytes(4, "little") + data[188:]
    elif damage == "garbage":
        data = bytes(range(256))
    with pytest.raises(M.BadMessage):
        M.decode_cloud(data)


def test_imu_is_converted_from_g():
    t, v, _ = M.decode_imu(M.encode_imu(7.25, [0.1, 0.2, 0.3], [0, 0, -1]))
    assert t == 7.25 and np.allclose(v, [0.1, 0.2, 0.3, 0, 0, -9.80665])
    assert len(M.encode_imu(0, [0] * 3, [0, 0, 1])) == 324      # size recorded on the real robot
    for gyro, acc in (([np.nan, 0, 0], [0, 0, 1]), ([0, 0, 0], [0, 0, 0]), ([99, 0, 0], [0, 0, 1])):
        with pytest.raises(M.BadMessage):
            M.decode_imu(M.encode_imu(1.0, gyro, acc))


def low_state(tick=1, remote=None, quat_wxyz=(1, 0, 0, 0)) -> bytes:
    b = bytearray(4 + M.LOW_STATE_SIZE)
    b[1] = 1

    def put(name, kind, values):
        a = np.asarray(values, kind).tobytes()
        o = 4 + M._OFFSETS[name][0]
        b[o:o + len(a)] = a

    put("mode_machine", "u1", 5), put("tick", "<u4", tick), put("imu.quat", "<f4", quat_wxyz)
    put("remote", "u1", list(M.encode_remote() if remote is None else remote))
    put("motor28.q", "<f4", 0.75), put("motor3.motorstate", "<u4", 7)
    return bytes(b)


def test_low_state():
    s = M.decode_low_state(low_state(quat_wxyz=(0.8, 0, 0, 0.6)))
    assert np.allclose(s.quat_xyzw, [0, 0, 0.6, 0.8]) and s.mode_machine == 5
    assert s.q.shape == (29,) and s.q[28] == 0.75 and s.motor_errors == [3]
    assert M.LOW_STATE_SIZE == 2088             # serialized size of the official type, checked against CycloneDDS
    for bad in (low_state()[:-1], low_state(quat_wxyz=(0, 0, 0, 0)), low_state(quat_wxyz=(np.nan, 0, 0, 0))):
        with pytest.raises(M.BadMessage):
            M.decode_low_state(bad)


def test_sport_state_refuses_the_go2_type():
    data = M.CdrWriter().put("I", 501, 3, 0).put("f", 0.0).done()
    assert M.decode_sport_state(data).fsm_id == 501
    with pytest.raises(M.BadMessage):
        M.decode_sport_state(data + bytes(200))


def test_remote():
    r = M.decode_remote(M.encode_remote(lx=0.1, ly=0.2, rx=0.3, ry=0.4, buttons=("L2", "B")))
    assert np.allclose(r.sticks, (0.1, 0.2, 0.3, 0.4)) and r.buttons == {"L2", "B"} and r.damp
    assert M.decode_remote(bytes(40)) is None
    with pytest.raises(M.BadMessage):
        M.decode_remote(M.encode_remote(lx=float("nan")))
    m = M.RemoteMonitor()
    m.update(1.0, M.encode_remote())
    assert m.last_valid == 1.0 and not m.active(1.0)
    m.update(2.0, M.encode_remote(buttons=("A",)))
    m.update(2.1, M.encode_remote())
    assert m.active(2.4) and not m.active(2.6) and not m.estop(2.1)
    m.update(3.0, bytes(40))
    assert m.last_valid == 2.1


# ---- clock and hub ---------------------------------------------------------------------------------
def test_host_clock_is_accurate_and_smooth():
    rng = np.random.default_rng(0)
    clock, offset, errors = HostClock(), 1.7e9, []
    for k in range(6000):
        t = 100 + k * 0.005
        host = clock.update(t * (1 + 2e-5) + offset, t + 0.001 + rng.exponential(0.004))
        if host is not None:
            errors.append(host - t)
    e = np.array(errors)
    assert len(e) == 6000 - 200 and np.abs(e[2000:] - 0.001).max() < 5e-4
    assert np.abs(np.diff(e)).max() * 20 < 1e-4       # change over one scan of 100 ms


def test_host_clock_restart():
    clock = HostClock()
    for k in range(400):
        clock.update(k * 0.005, 50 + k * 0.005)
    assert clock.update(1e6, 52.0) is None            # one odd stamp is ignored
    assert clock.update(2.0, 52.0) == pytest.approx(52.0)
    out = [clock.update(1000 + k * 0.005, 52.1 + k * 0.005) for k in range(400)]
    assert clock.resets == 1 and out[:150] == [None] * 150 and out[-1] == pytest.approx(52.1 + 399 * 0.005)


def test_host_clock_delay_is_not_a_restart():
    clock, out = HostClock(), []
    for k in range(1200):
        t = 10 + k * 0.005
        late = 1.5 if 600 <= k < 800 else 0.0         # a stalled network delivers old data
        out.append(clock.update(t + 7000, t + 0.001 + late))
    assert clock.resets == 0 and max(abs(h - (10 + k * 0.005)) for k, h in enumerate(out) if h) < 2e-3


@pytest.mark.parametrize("step", [1.0, -1.0, 0.1])
def test_host_clock_follows_a_stepped_sensor_clock(step):
    clock = HostClock()
    for k in range(1600):
        t = 10 + k * 0.005
        host = clock.update(t + 7000 + (step if k >= 600 else 0), t + 0.001)
    assert clock.resets == 1 and host == pytest.approx(t, abs=2e-3)


@pytest.mark.parametrize("growth", [np.inf, 0.01])
def test_a_lasting_delay_is_never_taken_for_an_offset(growth):
    """A queue that stays full: from some moment on every message comes 0.25 s later than it could. The data are old, and the
    safety gate has to see that for as long as it lasts."""
    rng, clock, error = np.random.default_rng(0), HostClock(), []
    for t in np.arange(0.0, 900.0, 0.02):
        late = min(0.25, growth * (t - 40.0)) if t > 40.0 else 0.0
        host = clock.update(t * (1 + 3e-5) + 7000, t + 0.001 + late + rng.exponential(0.002))
        if host is not None:
            error.append(host - t - 0.001)
    assert clock.resets == 0 and len(error) > 44900 and -0.002 < min(error) and max(error) < 0.02


@pytest.mark.parametrize("rate", [5e-4, -5e-4])
def test_a_host_clock_that_is_being_corrected_is_followed(rate):
    """A network time daemon lets the clock of the computer run up to 500 ppm faster or slower for some minutes."""
    rng, clock, error = np.random.default_rng(0), HostClock(), []
    for t in np.arange(0.0, 400.0, 0.02):
        now = t + rate * float(np.clip(t - 40.0, 0.0, 200.0))
        host = clock.update(t * (1 + 3e-5) + 7000, now + 0.001 + rng.exponential(0.002))
        if host is not None:
            error.append(host - now - 0.001)
    assert clock.resets == 0 and np.abs(error).max() < 0.02 and np.abs(error[-2000:]).max() < 0.001


@pytest.fixture
def hub():
    h = SensorHub(prefix=f"t{os.getpid()}_")
    yield h
    h.close()


def test_hub_keeps_lidar_and_imu_on_one_clock(hub):
    prefix = hub.imu_ring._shm.path.split("/")[-1].removesuffix(contract.IMU)
    imu, scan = contract.ring(contract.IMU, prefix=prefix), contract.ring(contract.SCAN, prefix=prefix)
    rng = np.random.default_rng(1)
    host = 100.0
    for k in range(600):
        t = host + k * 0.005
        if k not in (400, 401):
            hub.on_imu(M.encode_imu(t + 5000, [0, 0, 0.1], [0, 0, -1]), t + 0.002 + rng.exponential(0.003))
        if k % 20 == 19:
            hub.on_cloud(M.encode_cloud(t + 5000 - 0.1, cloud_points()), t + 0.012)
    rows, clouds = [], []
    while (m := imu.read()):
        rows.append(m[1][0])
    while (m := scan.read()):
        clouds.append(m[0])
    rows, clouds = np.array(rows), np.array(clouds)
    assert hub.counts["imu_lost"] == 2 and hub.counts["scan_lost"] == 0
    assert np.allclose(rows[:, 6], -M.GRAVITY)
    # The end of a scan coincides with an IMU sample; both must agree after the conversion.
    gap = np.abs(clouds[:, 1, None] + 1e-4 - rows[None, :, 0]).min(1)
    assert gap.max() < 1e-4 and not hub.problems()


def test_hub_reports_unrelated_clocks(hub):
    for k in range(400):
        t = 10 + k * 0.005
        hub.on_imu(M.encode_imu(t, [0, 0, 0], [0, 0, -1]), t)
        if k % 20 == 19:
            hub.on_cloud(M.encode_cloud(t + 0.3 - 0.1, cloud_points()), t)
    assert hub.problems() == ["lidar_imu_clock_mismatch"]


def test_hub_robot_state(hub):
    hub.on_low_state(low_state(1, M.encode_remote(lx=0.5)), 5.0)
    hub.on_low_state(low_state(1), 6.0)               # repeated content is not fresh
    hub.set_fsm(500, 5.0)
    r = hub.snapshot(5.1)
    assert r.t == 5.0 and r.remote_active and r.fsm_id == 500 and hub.counts["low_state_frozen"] == 1
    assert hub.snapshot(6.5).fsm_id is None
    hub.on_low_state(b"\0\1", 7.0)
    assert hub.counts["low_state_bad"] == 1
    # A repeated tick proves no life, but an emergency stop in it counts.
    hub.on_low_state(low_state(1, M.encode_remote(buttons=("L2", "B"))), 8.0)
    r = hub.snapshot(8.0)
    assert r.estop and r.remote_active and r.t == r.remote_t == 5.0


def test_hub_never_forwards_scans_backwards_in_time(hub):
    scan = contract.ring(contract.SCAN, prefix=f"t{os.getpid()}_")
    for k in range(400):
        hub.on_imu(M.encode_imu(k * 0.005, [0, 0, 0], [0, 0, -1]), 50 + k * 0.005)
    for t0, arrival in ((1.9, 52.0), (999.0, 52.05), (1.2, 52.05), (1.9, 52.05), (2.0, 52.1)):      # odd stamp, old, repeated
        hub.on_cloud(M.encode_cloud(t0, cloud_points()), arrival)
    out = []
    while (m := scan.read()):
        out.append(m[0][0])
    assert out == pytest.approx([51.9, 52.0]) and hub.counts["scan_out_of_order"] == 2 and hub.counts["scan_not_forwarded"] == 1


@pytest.mark.parametrize("kind", ["imu", "cloud", "sport", "low"])
def test_damaged_messages_raise_only_bad_message(kind):
    data, decode = {"imu": (M.encode_imu(5, [0] * 3, [0, 0, 1]), M.decode_imu), "cloud": (M.encode_cloud(5, cloud_points(40)), M.decode_cloud),
                    "sport": (M.CdrWriter().put("I", 1, 2, 3).put("f", 0.0).done(), M.decode_sport_state), "low": (low_state(), M.decode_low_state)}[kind]
    rng = np.random.default_rng(0)
    for _ in range(1500):
        b = bytearray(data)
        for i in rng.integers(0, min(len(b), 300), rng.integers(1, 5)):
            b[i] = rng.choice([0, 1, 255, rng.integers(256)])
        if rng.random() < 0.2:
            b = b[:rng.integers(len(b))]
        try:
            decode(bytes(b))
        except M.BadMessage:
            pass


def test_probe_statistics_survive_a_bad_message(monkeypatch):
    monkeypatch.setattr(dds, "types", dict)     # only needed for the comparison with discovered publishers
    s = Survey()
    imu, cloud = s.handler(dds.IMU), s.handler(dds.CLOUD)
    for k in range(200):
        imu(b"\0\1" if k == 100 else M.encode_imu(k * 0.005, [0, 0, 0], [0, 0, -1]), 50 + k * 0.005 + 0.001)
        if k % 20 == 19:
            cloud(b"" if k == 99 else M.encode_cloud(k * 0.005 - 0.1, cloud_points()), 50 + k * 0.005 + 0.01)
    t = timing(s.data[dds.IMU])
    assert t["n"] == 200 and t["lost"] == 1 and t["offset"] == pytest.approx(50.001) and t["lag"].max() < 0.01
    text = report([], s, 1.0, "0.10.5", 0, "lo")
    skew = float(re.search(r"最短滞后之差：(-?[\d.]+) ms", text)[1])
    assert skew == pytest.approx(9.1, abs=0.2)


# ---- permission ------------------------------------------------------------------------------------
def good():
    return dict(permit=Permit(True, True, "g1"), command=np.array([0.3, 0, 0]), header={"t": 100.0, "state": "active"},
                robot=RobotState(t=100.0, fsm_id=500, remote_t=100.0, mode_machine=5), problems=[])


def evaluate(gate, x, now, state="active", age=0.0):
    """One cycle at `now` with fresh robot data and a header of the given state and age."""
    x["robot"].t = x["robot"].remote_t = now
    return gate.evaluate(now, x["command"], {"t": now - age, "state": state}, x["robot"], x["problems"])


def ready_gate(x):
    """A gate that has already seen the supervisor in a disarmed state."""
    gate = MotionGate(x["permit"])
    gate._event = 99.0
    gate.evaluate(99.5, None, {"t": 99.5, "state": "ready"}, RobotState())
    assert not gate.latched
    return gate


def decide(x, now=100.05, gate=None):
    return (gate or ready_gate(x)).evaluate(now, x["command"], x["header"], x["robot"], x["problems"])


def test_all_conditions_met():
    for fsm in (500, 501, 801):
        x = good()
        x["robot"].fsm_id = fsm
        d = decide(x)
        assert d.live and not d.reasons and d.velocity[0] == 0.3


CASES = {
    "no_live_flag": lambda x: setattr(x["permit"], "flag", False),
    "no_confirmation": lambda x: setattr(x["permit"], "phrase", False),
    "robot_not_registered": lambda x: setattr(x["permit"], "robot", None),
    "wrong_robot_variant": lambda x: setattr(x["permit"], "mode_machine", 4),
    "no_command": lambda x: x.update(command=None, header=None),
    "command_stale": lambda x: x["header"].update(t=99.7),
    "command_stale:future": lambda x: x["header"].update(t=101.0),
    "command_stale:nan": lambda x: x["header"].update(t=float("nan")),
    "command_stale:infinite": lambda x: x["header"].update(t=float("inf")),
    "command_stale:none": lambda x: x["header"].update(t=None),
    "command_stale:text": lambda x: x["header"].update(t="100.0"),
    "command_stale:missing": lambda x: x["header"].pop("t"),
    "command_stale:clock_backwards": lambda x: [x["header"].update(t=5000.0), setattr(x["robot"], "t", 5000.0)],
    "command_invalid": lambda x: x.update(command=np.array([np.nan, 0, 0])),
    "command_invalid:inf": lambda x: x.update(command=np.array([np.inf, 0, 0])),
    "command_invalid:nan_yaw": lambda x: x.update(command=np.array([0.3, 0, np.nan])),
    "command_invalid:shape": lambda x: x.update(command=np.zeros(2)),
    "command_invalid:text": lambda x: x.update(command=np.array(["0.3", "0", "0"])),
    "command_invalid:object": lambda x: x.update(command=np.array([0.3, None, 0])),
    "robot_state_stale": lambda x: setattr(x["robot"], "t", 99.0),
    "robot_state_stale:nan": lambda x: setattr(x["robot"], "t", float("nan")),
    "robot_state_stale:future": lambda x: setattr(x["robot"], "t", 101.0),
    "remote_offline:nan": lambda x: setattr(x["robot"], "remote_t", float("nan")),
    "not_walking": lambda x: setattr(x["robot"], "fsm_id", 802),
    "not_walking:damping": lambda x: setattr(x["robot"], "fsm_id", 1),
    "fsm_unknown": lambda x: setattr(x["robot"], "fsm_id", None),
    "remote_offline": lambda x: setattr(x["robot"], "remote_t", 99.0),
    "remote_offline:never": lambda x: setattr(x["robot"], "remote_t", None),
    "remote_active": lambda x: setattr(x["robot"], "remote_active", True),
    "estop": lambda x: setattr(x["robot"], "estop", True),
    "lidar_imu_clock_mismatch": lambda x: x.update(problems=["lidar_imu_clock_mismatch"]),
    **{f"supervisor_not_active:{s}": (lambda x, s=s: x["header"].update(state=s)) for s in ("init", "ready", "hold", "latched", "ACTIVE", None)},
}


@pytest.mark.parametrize("name", CASES)
def test_every_missing_condition_means_shadow(name):
    x = good()
    CASES[name](x)
    d = decide(x)
    assert not d.live and not d.velocity.any() and name.split(":")[0] in d.reasons


@pytest.mark.parametrize("flag", ["remote_active", "estop"])
def test_takeover_latches_until_the_supervisor_has_reacted(flag):
    x = good()
    gate = ready_gate(x)
    assert evaluate(gate, x, 100.0).live
    setattr(x["robot"], flag, True)
    assert not evaluate(gate, x, 100.1).live
    # Written during the event: it says nothing about how the supervisor reacts to its end.
    assert not evaluate(gate, x, 100.2, "latched").live
    setattr(x["robot"], flag, False)
    assert not evaluate(gate, x, 100.3).live
    assert not evaluate(gate, x, 100.4, "latched", age=0.25).live       # header older than the event
    assert not evaluate(gate, x, 100.5).live
    assert not evaluate(gate, x, 100.6, "hold").live                    # returns to active without the operator
    assert not evaluate(gate, x, 100.7).live
    assert not evaluate(gate, x, 100.8, "latched").live
    assert evaluate(gate, x, 100.9).live


def test_restarted_adapter_waits_for_a_new_arming():
    x = good()
    gate = MotionGate(x["permit"])
    for k in range(5):
        assert evaluate(gate, x, 100 + 0.1 * k).reasons == ["start_latched"]
    assert not evaluate(gate, x, 100.5, "ready", age=1.0).live          # left over from before the start
    assert not evaluate(gate, x, 100.6).live
    evaluate(gate, x, 100.7, "ready")
    assert evaluate(gate, x, 100.8).live


def test_message_newer_than_the_cycle_is_not_stale():
    x = good()
    x["robot"].t = x["robot"].remote_t = 100.055        # arrived after `now` had been taken
    assert decide(x, 100.05).live


def command_input(prefix):
    c = CommandInput(prefix)
    return lambda: (setattr(c, "_checked", -np.inf), c.poll(time.monotonic()), c)[1:]


def test_command_input_survives_every_state_of_the_slot():
    prefix = f"t{os.getpid()}c_"
    path = Path("/dev/shm") / (prefix + contract.COMMAND)
    poll = command_input(prefix)
    try:
        assert not poll()[0]
        path.write_bytes(b"")                           # created, not sized yet
        assert not poll()[0]
        path.unlink()
        path.write_bytes(b"\xff" * 50000)               # foreign content
        poll()
        path.unlink()
        w = contract.slot(contract.COMMAND, True, prefix=prefix)
        w.write(np.array([0.3, 0, 0]), t=time.monotonic(), state="active")
        new, c = poll()
        assert new and c.command[0] == 0.3 and c.header["state"] == "active"
        # A stamp in the future is refused for good, also when that time has come.
        t = time.monotonic() + 0.1
        w.write(np.array([0.3, 0, 0]), t=t, state="active")
        poll()
        x = good()
        gate = ready_gate(x)
        x["robot"].t = x["robot"].remote_t = t
        time.sleep(0.12)
        assert gate.evaluate(t + 0.05, c.command, c.header, x["robot"]).reasons == ["command_stale"]
        w.close()
    finally:
        path.unlink(missing_ok=True)


def adapter_with(hub, prefix):
    """Complete main loop with a permitted gate and a fake port, without DDS."""
    port = FakePort()
    a = Adapter(hub, MotionGate(Permit(True, True, "g1")), SportSink(port).start(), prefix)
    return a, port


def run_loop(adapter, hub, writer, seconds, state="active", remote=None, vx=0.3, write=True):
    end, k = time.monotonic() + seconds, run_loop.tick
    while time.monotonic() < end:
        k += 1
        hub.on_low_state(low_state(k, remote), time.monotonic())
        hub.set_fsm(500, time.monotonic())
        if write:
            writer.write(np.array([vx, 0, 0]), t=time.monotonic(), state=state)
        adapter.step()
        time.sleep(0.01)
    run_loop.tick = k


run_loop.tick = 0


def test_main_loop_from_the_command_slot_to_the_port(hub):
    prefix = f"t{os.getpid()}_"
    # A crashed perception process leaves its last command behind.
    writer = contract.slot(contract.COMMAND, True, prefix=prefix)
    writer.write(np.array([0.3, 0, 0]), t=time.monotonic() - 1.0, state="active")
    adapter, port = adapter_with(hub, prefix)
    try:
        run_loop(adapter, hub, writer, 0.2, write=False)
        assert not port.calls
        run_loop(adapter, hub, writer, 0.2)             # fresh, but armed before this process started
        assert not port.calls and "start_latched" in adapter.gate.evaluate(0, None, None, RobotState()).reasons
        run_loop(adapter, hub, writer, 0.1, "ready")
        run_loop(adapter, hub, writer, 0.4)
        assert port.vx[-1] > 0.1
        run_loop(adapter, hub, writer, 0.1, remote=M.encode_remote(buttons=("L2", "B")))
        n = len(port.calls)
        run_loop(adapter, hub, writer, 0.8)             # the supervisor claims to be active all the time
        assert not any(port.vx[n:]) and port.vx[-1] == 0
        run_loop(adapter, hub, writer, 0.1, "latched")
        run_loop(adapter, hub, writer, 0.3)
        assert port.vx[-1] > 0
        run_loop(adapter, hub, writer, 0.5, write=False)        # the writer is gone, its last command stays in memory
        n = len(port.calls)
        run_loop(adapter, hub, writer, 0.3, write=False)
        assert port.vx[-3:] == [0, 0, 0] and len(port.calls) == n
        run_loop(adapter, hub, writer, 0.2, vx=float("nan"))
        assert len(port.calls) == n
    finally:
        adapter.close()
        writer.close()



@pytest.mark.parametrize("permitted", [True, False])
def test_the_safety_gate_learns_that_the_adapter_waits_for_the_operator(hub, permitted):
    """An adapter that has been started while the robot was released passes nothing on. The safety gate closes as well, which is what the
    adapter is waiting for, and says why. In shadow mode nothing of this matters."""
    prefix = f"t{os.getpid()}w_"
    control = Control(g1.core_config(), ControlConfig(need_robot=False), prefix)
    control.front.safety._armed = True              # nothing else is missing here that would end this within a second
    adapter, _ = adapter_with(hub, prefix)
    adapter.gate.permit.flag = permitted
    try:
        control.start()
        for k in range(60):
            hub.on_low_state(low_state(k, None), time.monotonic())
            hub.set_fsm(500, time.monotonic())
            adapter.step()
            time.sleep(0.01)
        assert control.front.safety.latched == ({"adapter_restarted"} if permitted else set())
        assert ("adapter_restarted" in control.status()["reasons"]) == permitted
        assert ("start_latched" in adapter.status.reasons) != permitted
    finally:
        adapter.close(), control.close()


def test_only_one_adapter_per_prefix():
    name = f"t{os.getpid()}_lock"
    f = Lock(name)
    with pytest.raises(SystemExit, match="another process"):
        Lock(name)
    f.close()
    Lock(name).close()
    assert not Path(f"/dev/shm/{name}.lock").exists()


def test_fsm_fallback_only_without_the_topic(hub):
    class Port:
        answers = iter([None, 1 / 3, 500, 801])

        def fsm_id(self):
            v = next(self.answers)
            if v == 1 / 3:
                raise OSError("write failed")
            return v

    stop = threading.Event()
    waits = iter([False] * 3 + [True])
    stop.wait = lambda _t: next(waits)
    poll_fsm(Port(), hub, stop)
    assert hub.robot.fsm_id == 500 and hub.counts["fsm_rpc_bad"] == 1
    hub.on_sport_state(M.CdrWriter().put("I", 1, 0, 0).put("f", 0.0).done(), time.monotonic())
    waits = iter([False, True])
    poll_fsm(Port(), hub, stop)
    assert hub.robot.fsm_id == 1


def test_permit(tmp_path):
    f, me = tmp_path / "robots.toml", {"hostname": "nx", "serial": "123"}
    env = {CONFIRM_VARIABLE: CONFIRM_PHRASE}
    f.write_text('[[robot]]\nname = "a"\nhostname = "nx"\nserial = "999"\n[[robot]]\nname = "b"\nserial = "123"\nmode_machine = 5\n')
    p = make_permit(True, f, env, me)
    assert (p.flag, p.phrase, p.robot, p.mode_machine) == (True, True, "b", 5)
    assert make_permit(True, f, {CONFIRM_VARIABLE: "1"}, me).phrase is False
    assert make_permit(True, f, env, {"hostname": "nx", "serial": None}).robot is None
    assert make_permit(True, None, env, me).robot is None
    for text in (b"[[robot]]\nname = 'all'\n", b"not toml", b"robot = 3\n", b"\xff\xfe"):
        f.write_bytes(text)
        assert make_permit(True, f, env, me).robot is None
    assert make_permit(True, tmp_path / "missing", env, me).robot is None


# ---- limits and sender -----------------------------------------------------------------------------
def test_limiter():
    c = LimitConfig()
    lim = Limiter(c)
    v = [lim.step(np.array([9.0, -9.0, 9.0]), k * 0.05) for k in range(40)]
    assert np.allclose(v[-1], np.array(c.v_max) * [1, -1, 1])
    assert np.abs(np.diff(v, axis=0)).max(0) == pytest.approx(np.array(c.acc) * 0.05)
    assert np.allclose(lim.step(np.array([0.1, 0, 0]), 2.0), [0.1, 0, 0])           # slowing down is immediate
    assert lim.step(np.array([-9.0, 0, 0]), 2.05)[0] == pytest.approx(-0.04)         # reversal starts from zero
    assert lim.step(np.array([0.6, 0, 0]), 60.0)[0] <= c.acc[0] * c.max_dt + 1e-9    # a pause is no free step
    for k in range(40):
        back = lim.step(np.array([-9.0, 0, 0]), 61 + k * 0.05)
    assert back[0] == pytest.approx(-c.v_back)
    assert not lim.step(np.array([np.nan, 0, 0]), 70.0).any()


class FakePort:
    def __init__(self, code=0):
        self.calls, self.code, self.block = [], code, threading.Event()
        self.block.set()

    def set_velocity(self, vx, vy, omega, duration):
        self.calls.append((time.monotonic(), vx, vy, omega, duration))
        self.block.wait(10)
        return self.code

    @property
    def vx(self):
        return [c[1] for c in self.calls]


def drive(sink, seconds, v=(0.3, 0, 0)):
    """Main loop at 100 Hz, returns the longest cycle in seconds."""
    worst, end = 0.0, time.monotonic() + seconds
    while (now := time.monotonic()) < end:
        sink.drive(np.array(v, float), now)
        worst = max(worst, time.monotonic() - now)
        time.sleep(0.01)
    return worst


def test_sink_repeats_then_sends_zeros_then_is_silent():
    port = FakePort()
    sink = SportSink(port).start()
    time.sleep(0.1)
    assert not port.calls                       # nothing is sent before motion is permitted
    drive(sink, 1.0)
    n = len(port.calls)
    assert 9 <= n <= 17 and {c[4] for c in port.calls} == {0.4} and port.vx == sorted(port.vx) and port.vx[-1] == pytest.approx(0.3)
    sink.stop()
    time.sleep(0.5)
    assert port.vx[-3:] == [0, 0, 0] and len(port.calls) - n in (3, 4)
    n = len(port.calls)
    time.sleep(0.2)
    assert len(port.calls) == n
    assert sink.close() and len(port.calls) == n


def test_braking_is_sent_at_once():
    port = FakePort()
    sink = SportSink(port, SinkConfig(rate=10.0)).start()
    drive(sink, 0.8)
    for _ in range(3):
        time.sleep(0.13)
        t = time.monotonic()
        sink.drive(np.array([0.3, 0, 0]), t)
        time.sleep(0.02)
        t = time.monotonic()
        sink.drive(np.array([0.1, 0, 0]), t)
        time.sleep(0.05)
        assert [c for c in port.calls if c[0] >= t][0][1] == pytest.approx(0.1)
        drive(sink, 0.4)
    sink.close()


def test_sink_stops_when_the_main_loop_hangs():
    port = FakePort()
    sink = SportSink(port).start()
    drive(sink, 0.3)
    last = time.monotonic()
    time.sleep(0.7)
    moving = [c[0] for c in port.calls if c[1]]
    assert port.vx[-3:] == [0, 0, 0] and moving[-1] - last < 0.35
    sink.close()


def test_exit_sends_zero():
    port = FakePort()
    sink = SportSink(port).start()
    drive(sink, 0.3)
    assert sink.close() and port.vx[-3:] == [0, 0, 0]
    sink.drive(np.array([0.3, 0, 0]), time.monotonic())
    time.sleep(0.1)
    assert port.vx[-1] == 0


def test_blocked_rpc_does_not_hold_up_the_main_loop():
    port = FakePort()
    sink = SportSink(port).start()
    drive(sink, 0.2)
    port.block.clear()
    worst = drive(sink, 1.3)
    assert worst < 0.05 and sink.stuck(time.monotonic())
    t = time.monotonic()
    assert sink.close(0.3) is False and time.monotonic() - t < 1.0
    assert port.vx[-1] == 0                     # last attempt from a separate thread
    port.block.set()


def test_failing_rpc_gets_zeros_only():
    port = FakePort(3104)
    sink = SportSink(port).start()
    drive(sink, 0.6)
    assert sink.failing and sink.last_code == 3104 and all(port.vx[:2]) and not any(port.vx[2:])
    port.code = 0
    drive(sink, 0.3)
    assert not sink.failing and port.vx[-1] > 0
    sink.close()


def test_pacing_survives_a_stop_that_is_withdrawn_during_a_call():
    port = FakePort()
    sink = SportSink(port).start()
    drive(sink, 0.3)
    for _ in range(20):                         # the gate closes for one cycle and opens again
        sink.stop()
        sink.drive(np.array([0.3, 0, 0]), time.monotonic())
    n = len(port.calls)
    drive(sink, 0.6)
    assert len(port.calls) - n <= 12
    sink.close()


def test_reversal_is_sent_at_once():
    port = FakePort()
    sink = SportSink(port, SinkConfig(rate=3.0)).start()
    drive(sink, 1.2)
    t = time.monotonic()
    while not [c for c in port.calls if c[0] >= t]:     # start right after a periodic call
        drive(sink, 0.01)
    t = time.monotonic()
    sink.drive(np.array([-0.3, 0, 0]), t)
    time.sleep(0.1)
    assert [c[1] for c in port.calls if c[0] >= t] and port.vx[-1] < 0
    sink.close()


def test_recovering_rpc_does_not_replay_old_movements():
    port = FakePort()
    sink = SportSink(port).start()
    drive(sink, 0.3)
    port.block.clear()
    drive(sink, 0.2)                            # the thread is stuck in a call by now
    n = len(port.calls)
    sink.stop()
    time.sleep(0.3)
    port.block.set()
    time.sleep(0.4)
    assert port.vx[n:] == [0, 0, 0]


def test_movement_decided_before_a_suspension_becomes_zero():
    port = FakePort()
    sink = SportSink(port)
    sink._send(np.array([0.3, 0, 0]), time.monotonic() - 0.2)
    sink._send(np.array([0.3, 0, 0]), time.monotonic())
    assert port.vx == [0, 0.3]


def test_raising_port_counts_as_failure():
    port = FakePort()
    port.set_velocity = lambda *a: 1 / 0
    sink = SportSink(port).start()
    drive(sink, 0.4)
    assert sink.failing and "ZeroDivisionError" in sink.last_error
    sink.close()


def test_duration_is_bounded():
    for d in (0.0, 0.05, 1.0, 864000.0):
        with pytest.raises(ValueError):
            SportSink(FakePort(), SinkConfig(duration=d))
    with pytest.raises(ValueError):
        DdsSportPort.set_velocity(object(), 0, 0, 0, 1.0)
    for api in (7101, 7102, 7104, 7106, 1001):
        with pytest.raises(ValueError):
            DdsSportPort._call(DdsSportPort.__new__(DdsSportPort), api, {})


def test_no_other_motion_service_is_reachable():
    calls = {k for k in vars(DdsSportPort) if not k.startswith("_")}
    assert calls == {"set_velocity", "fsm_id", "close"}
    root = Path(M.__file__).parent
    code = "\n".join((root / f).read_text() for f in ("motion.py", "dds.py", "dds_source.py", "__main__.py", "probe.py", "idl_types.py"))
    assert set(re.findall(r"\b7[01]\d\d\b", code)) == {"7001", "7105"}
    assert not re.search(r"LocoClient|MotionSwitcher|SetFsmId|rt/(user_)?lowcmd|arm_sdk|ZeroTorque\(|Damp\(|continous_move=", code)


def test_version_guard(monkeypatch):
    monkeypatch.setattr(importlib.metadata, "version", lambda _n: "11.1.1")
    with pytest.raises(SystemExit, match="refused"):
        require_cyclonedds()
    monkeypatch.setattr(importlib.metadata, "version", lambda _n: "0.10.5")
    assert require_cyclonedds() == "0.10.5"


# ---- DDS in the loop -------------------------------------------------------------------------------
def dds_python() -> str | None:
    check = "import importlib.metadata as m, unitree_sdk2py.idl; assert m.version('cyclonedds').startswith('0.10.')"
    for exe in (sys.executable, os.environ.get("G1_DDS_PYTHON")):
        if exe and subprocess.run([exe, "-c", check], capture_output=True).returncode == 0:
            return exe
    return None


@pytest.fixture(scope="module")
def dds_exe():
    exe = dds_python()
    if exe is None:
        pytest.skip("needs cyclonedds 0.10.x and unitree_sdk2py, set G1_DDS_PYTHON to an interpreter that has them")
    return exe


class Loop:
    """mock robot -> adapter -> channels -> this process -> adapter -> mock sport service"""

    def __init__(self, exe, tmp, live, seconds, faults=()):
        root = Path(__file__).parents[2]
        self.prefix, self.domain = f"t{os.getpid()}_{tmp.name[-6:]}_", str(100 + os.getpid() % 100)
        self.report = tmp / "report.json"
        registry = tmp / "robots.toml"
        registry.write_text(f'[[robot]]\nname = "mock"\nhostname = "{socket.gethostname()}"\nmode_machine = 5\n')
        env = {**os.environ, "PYTHONPATH": str(root), CONFIRM_VARIABLE: CONFIRM_PHRASE}
        args = ["--live", "--robots", str(registry)] if live else []
        run = lambda *a: subprocess.Popen([exe, "-m", *a, "--domain", self.domain], env=env, cwd=tmp, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        self.mock = run("realtime.g1_adapter.mock_robot", "--seconds", str(seconds), "--report", str(self.report), *[f"--fault={f}" for f in faults])
        self.adapter = run("realtime.g1_adapter", "--mock", "--prefix", self.prefix, *args)
        self.command = contract.slot(contract.COMMAND, True, prefix=self.prefix)
        self.status = self._attach(contract.ADAPTER)
        self.robot = self._attach(contract.ROBOT)
        self.imu, self.scan = contract.ring(contract.IMU, prefix=self.prefix), contract.ring(contract.SCAN, prefix=self.prefix)
        self.rows, self.scans = [], []

    def _attach(self, kind):
        end = time.monotonic() + 15
        while True:
            try:
                return contract.slot(kind, prefix=self.prefix)
            except FileNotFoundError:
                assert time.monotonic() < end and self.adapter.poll() is None, "adapter did not start"
                time.sleep(0.05)

    def drive(self, seconds, state="active", until=None):
        end = time.monotonic() + seconds
        status = {}
        while time.monotonic() < end and not (until and until(status)):
            self.command.write(np.array([0.3, 0.0, 0.0]), t=time.monotonic(), state=state, observation_age=0.0)
            while (m := self.imu.read()):
                self.rows.append((m[0][0], *m[1][0]))
            while (m := self.scan.read()):
                self.scans.append((*m[0][:3], len(m[1])))
            status = (self.status.read(only_new=False) or ({},))[0]
            time.sleep(0.05)
        return status

    def finish(self):
        out = self.adapter.communicate(timeout=15)[0] if self.adapter.poll() is not None else self._terminate()
        time.sleep(0.6)                         # the last commands expire
        self.mock.send_signal(signal.SIGTERM)
        self.mock.communicate(timeout=30)
        return json.loads(out.strip().splitlines()[-1]), json.loads(self.report.read_text())

    def _terminate(self):
        self.adapter.send_signal(signal.SIGTERM)
        return self.adapter.communicate(timeout=15)[0]

    def close(self):
        for p in (self.adapter, self.mock):
            if p.poll() is None:
                p.kill()
                p.communicate()
        for x in (*Path("/dev/shm").glob(self.prefix + "*"), Path(f"/dev/shm/g1_adapter_live_domain{self.domain}.lock")):
            x.unlink(missing_ok=True)


def test_dds_types_match_the_decoder(dds_exe):
    code = """
from realtime.g1_adapter import dds, messages as M
from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowState_ as new
s = new(); s.mode_machine = 5; s.tick = 77; s.imu_state.quaternion = [0.8, 0, 0, 0.6]; s.wireless_remote = list(range(40))
for i in range(35): s.motor_state[i].q = i / 8; s.motor_state[i].motorstate = i % 2; s.motor_state[i].temperature = [1, 40 + i]
d = M.decode_low_state(s.serialize())
assert (d.mode_machine, d.tick, d.motor_temperature, d.remote) == (5, 77, 68.0, bytes(range(40)))
assert d.q.tolist() == [i / 8 for i in range(29)] and d.motor_errors == list(range(1, 29, 2)) and abs(d.quat_xyzw[2] - 0.6) < 1e-6
import numpy as np
T = dds.types(); p = np.zeros(10, M.FACTORY_POINT)
c = T[dds.CLOUD].deserialize(M.encode_cloud(3.5, p)); assert c.width == 10 and c.point_step == 22 and [f.name for f in c.fields][-1] == "time"
m = T[dds.IMU].deserialize(M.encode_imu(3.5, [1, 2, 3], [4, 5, 6])); assert m.angular_velocity.z == 3 and m.linear_acceleration.x == 4
assert M.decode_sport_state(T[dds.SPORT_STATE](801, 3, 0, 0.0).serialize()).fsm_id == 801
"""
    env = {**os.environ, "PYTHONPATH": str(Path(__file__).parents[2])}
    r = subprocess.run([dds_exe, "-c", code], env=env, capture_output=True, text=True)
    assert r.returncode == 0, r.stderr[-800:]


def test_dds_shadow_mode_transmits_nothing(dds_exe, tmp_path):
    loop = Loop(dds_exe, tmp_path, live=False, seconds=40)
    try:
        s = loop.drive(3.0)
        assert s["shadow"] and {"no_live_flag", "robot_not_registered"} <= set(s["reasons"])
        summary, report = loop.finish()
        assert report["received"] == [] and summary["sent"] == 0 and summary["commands"] == summary["rejected"] > 20
        assert summary["counts"]["imu"] > 200
    finally:
        loop.close()


def test_dds_closed_loop(dds_exe, tmp_path):
    loop = Loop(dds_exe, tmp_path, live=True, seconds=40, faults=["takeover:8:0.3"])
    try:
        s = loop.drive(1.0, state="ready")
        assert s["shadow"] and "supervisor_not_active" in s["reasons"]
        s = loop.drive(6.0, until=lambda s: s.get("sent", 0) > 15 and len(loop.rows) > 300)
        assert not s["shadow"] and s["last_code"] == 0
        rows, scans = np.array(loop.rows), np.array(loop.scans)
        assert loop.imu.lost == loop.scan.lost == 0 and len(scans) > 5
        assert (np.diff(rows[:, 1]) > 0).all() and abs(rows[:, 7].mean() + M.GRAVITY) < 0.5
        assert (scans[:, 3] > 10000).all() and np.allclose(scans[:, 1] - scans[:, 0], 0.1, atol=1e-3)
        head, q = loop.robot.read(only_new=False)
        assert head["fsm_id"] == 500 and head["mode_machine"] == 5 and q.shape == (29,)
        s = loop.drive(10.0, until=lambda s: "takeover_latched" in s.get("reasons", ()))
        assert "takeover_latched" in s["reasons"]
        assert loop.drive(1.0)["shadow"]        # stays closed although the supervisor claims to be active
        summary, report = loop.finish()
        r = np.array(report["received"])
        assert summary["rpc_failures"] == 0 and (r[:, 4] == 0.4).all()
        assert (r[-3:, 1:4] == 0).all() and r[:, 1].max() == pytest.approx(0.3)
        moving = r[r[:, 1] > 0]
        assert moving[-1, 0] - report["start"] < 8.6
    finally:
        loop.close()


def test_dds_termination_sends_zero(dds_exe, tmp_path):
    loop = Loop(dds_exe, tmp_path, live=True, seconds=40)
    try:
        loop.drive(1.0, state="ready")
        assert not loop.drive(6.0, until=lambda s: s.get("sent", 0) > 5)["shadow"]
        _, report = loop.finish()
        r = np.array(report["received"])
        assert r[:, 1].max() > 0 and (r[-3:, 1:4] == 0).all()
    finally:
        loop.close()
