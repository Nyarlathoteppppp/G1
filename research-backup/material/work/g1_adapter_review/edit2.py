from pathlib import Path
R=Path("/home/user/G1/realtime")
def sub(f, pairs):
    p=R/f; s=p.read_text()
    for a,b in pairs:
        assert s.count(a)==1,(f,s.count(a),a[:80]); s=s.replace(a,b)
    p.write_text(s)
sub("g1_adapter/__main__.py",[
("        except (ValueError, KeyError, TypeError, struct.error):     # not written by contract.slot\n","        except Exception:           # not written by contract.slot; without a header nothing moves\n"),
("import struct\n",""),
])
sub("tests/test_g1_adapter.py",[
('''def decide(x, now=100.05, gate=None):
    return (gate or MotionGate(x["permit"])).evaluate(now, x["command"], x["header"], x["robot"], x["problems"])
''','''def evaluate(gate, x, now, state="active", age=0.0):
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
'''),
('''    "command_stale:future": lambda x: x["header"].update(t=101.0),
''','''    "command_stale:future": lambda x: x["header"].update(t=101.0),
    "command_stale:nan": lambda x: x["header"].update(t=float("nan")),
    "command_stale:infinite": lambda x: x["header"].update(t=float("inf")),
    "command_stale:none": lambda x: x["header"].update(t=None),
    "command_stale:text": lambda x: x["header"].update(t="100.0"),
    "command_stale:missing": lambda x: x["header"].pop("t"),
    "command_stale:clock_backwards": lambda x: [x["header"].update(t=5000.0), setattr(x["robot"], "t", 5000.0)],
'''),
('''    "command_invalid:shape": lambda x: x.update(command=np.zeros(2)),
''','''    "command_invalid:inf": lambda x: x.update(command=np.array([np.inf, 0, 0])),
    "command_invalid:nan_yaw": lambda x: x.update(command=np.array([0.3, 0, np.nan])),
    "command_invalid:shape": lambda x: x.update(command=np.zeros(2)),
    "command_invalid:text": lambda x: x.update(command=np.array(["0.3", "0", "0"])),
    "command_invalid:object": lambda x: x.update(command=np.array([0.3, None, 0])),
'''),
('''    "robot_state_stale": lambda x: setattr(x["robot"], "t", 99.0),
''','''    "robot_state_stale": lambda x: setattr(x["robot"], "t", 99.0),
    "robot_state_stale:nan": lambda x: setattr(x["robot"], "t", float("nan")),
    "robot_state_stale:future": lambda x: setattr(x["robot"], "t", 101.0),
    "remote_offline:nan": lambda x: setattr(x["robot"], "remote_t", float("nan")),
'''),
('''    x = good()
    gate = MotionGate(x["permit"])
    assert decide(x, gate=gate).live
    setattr(x["robot"], flag, True)
    assert not decide(x, gate=gate).live
    setattr(x["robot"], flag, False)
    assert not decide(x, gate=gate).live
    x["header"]["state"] = "latched"
    assert not decide(x, gate=gate).live
    x["header"]["state"] = "active"
    assert decide(x, gate=gate).live
''','''    x = good()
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
'''),
('''def test_permit(tmp_path):
''','''def command_input(prefix, rate_limit=False):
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
        path.write_bytes(b"\\xff" * 50000)               # foreign content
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


def test_only_one_adapter_per_prefix():
    name = f"t{os.getpid()}_lock"
    f = lock_instance(name)
    try:
        with pytest.raises(SystemExit, match="another adapter"):
            lock_instance(name)
        f.close()
        lock_instance(name).close()
    finally:
        Path(f"/dev/shm/{name}.lock").unlink()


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
'''),
('''    for text in ("[[robot]]\\nname = 'all'\\n", "not toml", "robot = 3\\n"):
        f.write_text(text)
        assert make_permit(True, f, env, me).robot is None
''','''    for text in (b"[[robot]]\\nname = 'all'\\n", b"not toml", b"robot = 3\\n", b"\\xff\\xfe"):
        f.write_bytes(text)
        assert make_permit(True, f, env, me).robot is None
'''),
('''def test_raising_port_counts_as_failure():
''','''def test_pacing_survives_a_stop_that_is_withdrawn_during_a_call():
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
'''),
('''        DdsSportPort.set_velocity(object(), 0, 0, 0, 1.0)
''','''        DdsSportPort.set_velocity(object(), 0, 0, 0, 1.0)
    for api in (7101, 7102, 7104, 7106, 1001):
        with pytest.raises(ValueError):
            DdsSportPort._call(DdsSportPort.__new__(DdsSportPort), api, {})
'''),
('''    hub.on_low_state(b"\\0\\1", 7.0)
    assert hub.counts["low_state_bad"] == 1
''','''    hub.on_low_state(b"\\0\\1", 7.0)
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


def test_probe_statistics_survive_a_bad_message():
    s = Survey()
    imu, cloud = s.handler(dds.IMU), s.handler(dds.CLOUD)
    for k in range(200):
        imu(b"\\0\\1" if k == 100 else M.encode_imu(k * 0.005, [0, 0, 0], [0, 0, -1]), 50 + k * 0.005 + 0.001)
        if k % 20 == 19:
            cloud(b"" if k == 99 else M.encode_cloud(k * 0.005 - 0.1, cloud_points()), 50 + k * 0.005 + 0.01)
    t = timing(s.data[dds.IMU])
    assert t["n"] == 200 and t["lost"] == 1 and t["offset"] == pytest.approx(50.001) and t["lag"].max() < 0.01
    text = report([], s, 1.0, "0.10.5", 0, "lo")
    skew = float(re.search(r"最短滞后之差：(-?[\\d.]+) ms", text)[1])
    assert skew == pytest.approx(9.1, abs=0.2)
'''),
('''from realtime.g1_adapter import messages as M
from realtime.g1_adapter.dds import require_cyclonedds
''','''from realtime.g1_adapter import dds
from realtime.g1_adapter import messages as M
from realtime.g1_adapter.__main__ import Adapter, CommandInput, lock_instance, poll_fsm
from realtime.g1_adapter.dds import require_cyclonedds
'''),
('''from realtime.runtime import contract
from realtime.runtime.contract import RobotState
''','''from realtime.g1_adapter.probe import Survey, report, timing
from realtime.runtime import contract
from realtime.runtime.contract import RobotState
'''),
])
