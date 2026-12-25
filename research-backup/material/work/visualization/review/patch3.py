p='/home/user/G1/realtime/tests/test_visualization.py'; s=open(p).read()
def rep(a,b,n=1):
    global s
    assert s.count(a)==n,(s.count(a),a); s=s.replace(a,b)
rep("""    assert 100_000 <= c.in_flight < 100_000 + 2 * live.CHUNK
    assert len(c.blocks) <= len(view.store)""","""    assert c.window <= c.in_flight < c.window + 2 * live.CHUNK
    assert len(c.missing) + len(c.changed) <= len(view.store)""")
a=s.index("def test_failure_in_update"); b=s.index("def test_http_page")
s=s[:a]+'''def erase_corner(core):
    cells = np.stack(np.meshgrid(np.arange(0, 25), np.arange(0, 25), [0]), -1).reshape(-1, 3).astype(np.int32)
    core.color.erase_cells(cells, 0.05, 100)


def test_failure_in_update_does_not_reach_the_caller(core, view, monkeypatch, caplog):
    a = Mirror(view)
    monkeypatch.setattr(view, "_map", lambda *a: 1 / 0)
    view.update(0.0)
    view.update(1.0)
    assert core.lat.summary()["events"]["live_view_error"] == 2
    assert len(caplog.records) == 1
    assert pr.decode_json(a.read().last[Type.STATUS])["errors"] == 2


def test_failing_part_loses_no_map_changes(core, view, monkeypatch):
    a = Mirror(view)
    floor(core, 0, 2)
    now = flush(view, 0.0)
    with monkeypatch.context() as m:
        m.setattr(view, "_status", lambda now: 1 / 0)               # fails in the calling thread
        erase_corner(core)
        view.update(now + 1)
        m.setattr(view, "_status", lambda now: {"x": float("nan")})  # fails in the network thread
        floor(core, 3, 4, scan=2)
        view.update(now + 2)
        view.update(now + 3)
    same_map(a.read(), core)
    assert core.lat.summary()["events"]["live_view_error"] == 3


def test_deletion_is_not_forgotten_when_the_map_stops_changing(core, view):
    a = Mirror(view)
    floor(core, 0, 2)
    now = flush(view, 0.0) + 1
    T = np.eye(4)
    for k, x in enumerate((5.0, -3.0)):             # two corrections in quick succession, then nothing
        T[0, 3] = x
        core.color.reanchor([T])
        view.update(now + 0.1 * k)
    flush(view, now + 0.2)
    view.update(now + 30)
    same_map(a.read(), core)


def test_another_map_replaces_the_old_one(core, view):
    a = Mirror(view)
    for k in range(5):
        floor(core, 0, 2, scan=k)
    now = flush(view, 0.0)
    core.color = _core.ColorMap()
    floor(core, 6, 7)
    flush(view, now + 1)
    same_map(a.read(), core)


def test_a_stop_is_sent_at_once(core, view):
    from realtime.safety.supervisor import SafetyInput

    a = Mirror(view)
    view.update(0.0)
    view.update(0.1)
    assert a.read().kinds.count(Type.STATUS) == 1
    core.last_safety = core.safety.step(SafetyInput(
        now=0.2, lidar_age=9.0, imu_age=9.0, command=np.zeros(3), command_age=0.0, match_ratio=1.0, position_sigma=0.0, localisation_ok=False,
        tilt=0.0, body_rate=0.0, velocity=np.zeros(3), points_body=None, points_age=9.0, estop=True))
    view.update(0.2)
    s = pr.decode_json(a.read().last[Type.STATUS])
    assert s["safety"] == core.last_safety.state.value and "estop" in s["reasons"]


def test_message_ages_can_be_judged_by_the_page(core, view):
    """A page that is opened while the mapping thread hangs must not show the last pose as new."""
    with view._lock:
        view._inbox[Type.POSE] = (0.0, np.eye(4), np.zeros(3), 0.02, time.monotonic() - 60.0)
    view.update(0.0)
    a = Mirror(view).read()
    clock, host = pr.decode_json(a.last[Type.HELLO])["clock"], struct.unpack_from("<d", a.last[Type.POSE], 48)[0]
    assert abs(clock - time.monotonic()) < 5.0 and 59.0 < clock - host < 65.0


def test_window_follows_the_speed_of_the_link(monkeypatch):
    clock = [100.0]
    monkeypatch.setattr(live.time, "monotonic", lambda: clock[0])
    c = live.Client(None, [], [])

    def transfer(rate):
        """Keeps the window full for ten seconds, returns how long a new message would wait."""
        for _ in range(int(10 * rate / 65536)):
            while c.in_flight < c.window:
                c.seq += 1
                c.sent(65536)
            clock[0] += 65536 / rate
            c.on_ack(c.flight[0][0])
        return c.in_flight / rate

    assert transfer(250e3) < 0.6
    assert transfer(20e6) < 0.1 and c.window == live.WINDOW
    assert transfer(250e3) < 0.6


def test_changes_overtake_the_initial_transfer():
    c = live.Client(None, range(1000), [])
    c.changed.update(dict.fromkeys([900, 2000]))
    c.turn = 1
    assert [c.pop() for _ in range(3)] == [900, 2000, 0]
    c.changed.update(dict.fromkeys(range(3000, 9000)))
    c.turn = 4
    assert c.pop() == 1
    c.turn = 5
    assert c.pop() == 3000 and 900 not in c.missing


def test_trajectory_stays_short():
    backend, tr = MapBackend(), live.Trajectory(capacity=100)
    for x in np.arange(0, 200, 0.16):
        tr.add(backend, np.array([x, 0.0, 0.0]))
    assert 45 <= len(tr.xyz) <= 100 and tr.xyz[0, 0] == 0
    step = np.diff(tr.xyz[:, 0])
    assert step.min() > 0 and step.max() < 2.2 * tr.spacing and tr.xyz[-1, 0] > 200 - tr.spacing - 0.2


def test_replay_reports_a_broken_file():
    from realtime.visualization.demo import prefetch

    def items():
        yield 1
        raise OSError("broken")

    it = prefetch(items())
    assert next(it) == 1
    with pytest.raises(OSError):
        next(it)


'''+s[b:]
rep('''def test_port_in_use_is_reported''','''def test_close_does_not_wait_for_idle_connections(core):
    import socket

    view = live.LiveView(core, port=0)
    with socket.create_connection(("127.0.0.1", view.port)):
        time.sleep(0.1)
        start = time.monotonic()
        view.close()
        assert time.monotonic() - start < 3.0 and not view._thread.is_alive()
    view.update(0.0)          # late call from another thread: counted, not raised
    assert core.lat.summary()["events"]["live_view_error"] == 1


def test_port_in_use_is_reported''')
open(p,'w').write(s)
