P="/home/user/G1/realtime/tests/test_lingbot_local.py"; s=open(P).read()
def sub(a,b):
    global s
    assert s.count(a)==1,(s.count(a),a); s=s.replace(a,b)
sub('''def test_patches_layout():''','''@pytest.mark.parametrize("model", ["pinhole", "equidistant"])
def test_virtual_view_of_a_large_image_does_not_alias(model):
    """A 3 x larger source with one-pixel stripes has to turn grey, and positions must not shift."""
    cam = CameraModel("c", 1920, 1280, np.array([[984.0, 0, 952], [0, 984.0, 638], [0, 0, 1]]), np.zeros(4), model)
    K, R = L.view_intrinsics(L.LingBotLocalConfig()), L.R_FLU_OPTICAL @ np.eye(3)
    stripes = np.zeros((1280, 1920, 3), np.uint8)
    stripes[:, ::2] = 200
    out, _ = L.virtual_view(stripes, cam, np.eye(3), K, (640, 480))
    assert abs(out[200:280, 280:360].mean() - 100) < 3 and out[200:280, 280:360].std() < 20    # plain interpolation: above 40
    d = R @ np.array([-0.3, 0.2, 1.0])
    out, valid = L.virtual_view(dot_image(cam, R, d), cam, np.eye(3), K, (640, 480))
    assert np.linalg.norm(centroid(out) - (K[:2, 2] + K[0, 0] * np.array([-0.3, 0.2]))) < 0.1 and valid > 0.8


def test_patches_layout():''')
sub('''def test_camera_offset_on_a_curve''','''def test_bad_poses_and_network_outputs_are_rejected():
    class Overflow(EchoBackend):
        broken = False

        def head(self, *a):
            xyz, logits, arrival = super().head(*a)
            return (xyz * np.nan if self.broken else xyz), logits, arrival

    be = Overflow()
    p = L.LingBotLocalPlanner(be, g1.forward_camera(), make(L.R_FLU_OPTICAL, [0.1, 0, 1.2]))
    im, route = np.zeros((480, 640, 3), np.uint8), [[0, 0], [5, 0]]
    p.predict(im, 1.0, np.eye(4), route)
    with pytest.raises(ValueError, match="finite"):
        p.predict(im, 1.2, np.full((4, 4), np.nan), route)
    assert len(p.history.keyframes) == 1 and p.history.last.t == 1.0        # the bad pose left no trace
    be.broken = True
    with pytest.raises(ValueError, match="non-finite"):
        p.predict(im, 1.4, np.eye(4), route)
    be.broken = False
    assert p.predict(im, 1.6, np.eye(4), route).image_ages == [0.0]         # started over without the suspicious features


def test_camera_offset_on_a_curve''')
sub('''# ---- comparison with the released planner''','''def test_watchdog_survives_a_failed_start(monkeypatch):
    """Shared memory may be exhausted for a moment. The supervising thread must report that and try again."""
    from realtime.vision import worker as W

    real, calls = W.SharedLatest, []

    def flaky(*a):
        calls.append(a)
        if len(calls) == 2:
            raise OSError(28, "No space left on device")
        return real(*a)
    monkeypatch.setattr(W, "SharedLatest", flaky)
    with worker("nospace") as w:
        assert w.wait_ready(20) and w.restarts == 1 and "No space" in w.last_error
        w.submit(np.full(4, 3, np.uint8), time.monotonic(), n=1)
        assert wait_result(w).data[0] == 3


def test_slow_status_reads_do_not_stop_a_healthy_child():
    with worker("overtaken") as w:
        assert w.wait_ready(20)
        read = w._status.read
        w._started -= 1e6                                                  # as if it had been running for a long time
        w._status.read = lambda only_new=True: None                        # the writer overtook every attempt
        time.sleep(0.2)
        w._status.read = read
        time.sleep(0.1)
        assert w.restarts == 0 and w.state == "ready"


# ---- comparison with the released planner''')
open(P,"w").write(s)
