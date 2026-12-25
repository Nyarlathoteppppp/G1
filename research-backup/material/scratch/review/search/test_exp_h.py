"""Two cameras (`--camera factory --camera forward`): whose pictures does the detector get? Real MapServer and Semantics, fake detector with a latency."""
from collections import Counter
from types import SimpleNamespace

import numpy as np

from realtime.config import g1
from realtime.runtime.map_server import MapServer
from realtime.sensors.camera_file import named_camera
from realtime.tests.conftest import run  # noqa: F401
from realtime.tests.test_search import found


def trial(packets, order, phases, latency, rate=15.0):
    m = MapServer(g1.core_config())
    clock = SimpleNamespace(t=0.0)
    d = SimpleNamespace(sent=None, log=[])

    class Detector:
        busy = property(lambda self: d.sent is not None)

        def submit(self, image, t, phrases):
            d.sent = (t, clock.t)
            return True

        def poll(self):
            if d.sent is None or clock.t < d.sent[1] + latency:
                return None
            t, d.sent = d.sent[0], None
            return t, found(), {}
    m.look_with(Detector())
    m.semantics.eager = True                                  # a search is running
    cams = [named_camera(n, (320, 240)) for n in order]
    image = np.full((240, 320, 3), 120, np.uint8)
    inner = m.semantics.on_image

    def count(cam, *a):
        ok = inner(cam, *a)
        if ok:
            d.log.append(cam.name)
        return ok
    m.semantics.on_image = count
    events = [(p.t + 0.05, 0, "scan", p) for p in packets]
    t0, t1 = packets[0].t, packets[-1].t
    for k, ph in enumerate(phases):
        events += [(t + 0.045, 1 + k, "image", (k, t)) for t in np.arange(t0 + ph, t1, 1 / rate)]
    events += [(t, 9, "background", None) for t in np.arange(t0 + 0.13, t1, 0.2)]
    for when, _, kind, x in sorted(events, key=lambda e: e[:2]):
        clock.t = when
        if kind == "scan":
            m.on_packet(x)
        elif kind == "image":
            m.offer_image(x[0], cams[x[0]], image, float(x[1]))
        else:
            m.background(when)
    return Counter(d.log)


def test_two_cameras(run):
    rng = np.random.default_rng(0)
    for order in (("factory", "forward"), ("forward", "factory")):
        for latency in (0.3, 0.5, 1.0, 2.5):
            out = [dict(trial(run[1], order, rng.uniform(0, 1 / 15, 2), latency)) for _ in range(3)]
            print(order, f"latency {latency} s:", out)
