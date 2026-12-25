"""Candidate A: `offer_image` keeps only the newest picture until a scan covers it. How many pictures are used when the scans arrive later? Real MapServer, a camera of 15 Hz whose pictures arrive 40 ms after
the exposure (its default rate), scans of a real packet sequence that arrive `lag` after their last point. Pure bookkeeping, simulated clock."""
import numpy as np

from realtime.config import g1
from realtime.runtime.map_server import MapServer
from realtime.sensors.camera_file import named_camera
from realtime.tests.conftest import run  # noqa: F401


def test_lag(run):
    packets, cam, image = run[1], named_camera("forward", (320, 240)), np.full((240, 320, 3), 120, np.uint8)
    print()
    for rate in (15.0, 30.0):
        for lag in (0.03, 0.05, 0.07, 0.09, 0.105, 0.12, 0.15, 0.3):
            used = []
            for phase in (0.0, 0.021, 0.047):
                m = MapServer(g1.core_config())
                n = []
                inner = m.on_image
                m.on_image = lambda *a, **k: n.append(a[3]) or inner(*a, **k)
                events = [(p.t + lag, 0, p) for p in packets] + [(t + 0.04, 1, t) for t in np.arange(packets[0].t + phase, packets[-1].t, 1 / rate)]
                for _, kind, x in sorted(events, key=lambda e: e[:2]):
                    m.on_packet(x) if kind == 0 else m.offer_image(0, cam, image, float(x))
                used.append(len(n))
            seconds = packets[-1].t - packets[0].t
            print(f"   camera {rate:.0f} Hz, scans {1e3 * lag:.0f} ms after their last point: {np.mean(used) / seconds:.2f} pictures/s used (three phases {used}, {seconds:.0f} s)")
