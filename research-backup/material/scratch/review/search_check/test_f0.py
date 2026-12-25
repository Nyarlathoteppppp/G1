"""Finding 0: a cancel while the search is asking. Real shared-memory inbox, real Mapping object (no camera, no detector weights)."""
import threading
import time
from types import SimpleNamespace

import numpy as np

from realtime.config import g1
from realtime.runtime.links import ask
from realtime.runtime.processes import Mapping
from realtime.simulation.detector import word_vector
from realtime.tests.conftest import run  # noqa: F401
from realtime.runtime import contract
from realtime.runtime.messages import Report, ScanPacket


class Det:
    """Interface of RemoteDetector: takes a picture, answers when told to."""
    def __init__(self):
        self.busy, self.out = False, None

    def submit(self, image, t, phrases):
        return True

    def poll(self):
        o, self.out = self.out, None
        return o


def test_cancel_between_processes(run):
    prefix = "revchk0_"
    odom = contract.ring(contract.ODOM, True, prefix)
    report = contract.slot(contract.REPORT, True, prefix=prefix)
    m = Mapping(g1.core_config(), prefix=prefix, detector=Det())
    stop = threading.Event()
    try:
        # feed the map with the packets of a walk, with their stamps moved to now
        for p in run[1][:60]:
            m.map.on_packet(p)
            m.map.background(p.t)
        th = threading.Thread(target=m.run, args=(stop,), daemon=True)
        th.start()
        t0 = time.monotonic()
        a = ask("mapping", {"do": "find", "phrase": "cup"}, 5.0, prefix)
        time.sleep(0.5)
        b = ask("mapping", {"do": "cancel"}, 5.0, prefix)
        s = ask("mapping", {"do": "status"}, 5.0, prefix)
        print("\nfind ->", a, " cancel ->", b, "\nright after:", s["search"]["state"], "goal", m.map.planner.goal, f"{time.monotonic() - t0:.1f} s")
        seen = []
        while time.monotonic() - t0 < 14 and len(seen) < 3:
            time.sleep(0.1)
            st = (m.map.search.state.value, None if m.map.planner.goal is None else (m.map.planner.goal.id, m.map.planner.goal.position))
            if not seen or str(seen[-1][1]) != str(st):
                seen.append((round(time.monotonic() - t0, 1), st))
        for x in seen:
            print("   ", x)
        g = m.map.guidance(time.monotonic())
        print("guidance: goal", g.goal, "path", None if g.path is None else len(g.path), "phrase", g.phrase)
        c = ask("mapping", {"do": "cancel"}, 5.0, prefix)
        time.sleep(0.6)
        print("second cancel ->", c, m.map.search.state.value, m.map.planner.goal)
    finally:
        stop.set()
        th.join(5)
        m.close()
        odom.close(), report.close()
