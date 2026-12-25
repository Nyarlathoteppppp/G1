"""Finding 5: size of the grid against the ground that the robot has really covered, and the CPU time of one search step."""
import time

import numpy as np

from realtime import _core
from realtime.config import g1
from realtime.runtime.front import FrontEnd
from realtime.runtime.map_server import MapServer
from realtime.runtime.search import SearchState
from realtime.simulation.synthetic import walk
from realtime.simulation.world import World
from realtime.tests.conftest import feed
from realtime.tests.test_search import Task


def cpu(f, n=3):
    out = []
    for _ in range(n):
        t = time.process_time()
        f()
        out.append(1e3 * (time.process_time() - t))
    return float(np.median(out))


def floor(side):
    """A hall of side x side metres with pillars, the robot walks on a circle."""
    w = World(name="hall")
    h = side / 2
    w.floor(-h, -h, h, h).wall(-h, -h, h, -h).wall(-h, h, h, h).wall(-h, -h, -h, h).wall(h, -h, h, h)
    for x in np.arange(-h + 3, h, 6.0):
        for y in np.arange(-h + 3, h, 6.0):
            w.box(x, y, 0, x + 0.6, y + 0.6, 1.8)
    return w


def test_size():
    for side, radius, seconds in ((12, 3.0, 26.0), (24, 6.0, 48.0)):
        speed = 0.9
        world = floor(side)
        data = walk(world, seconds, speed=speed, turn_rate=speed / radius, start=(0.0, -radius), seed=3, points=8000)
        front, packets, k = FrontEnd(g1.core_config(), session=1.0), [], 0
        for scan in data.scans:
            j = np.searchsorted(data.imu[:, 0], scan.t_end + 0.012)
            front.on_imu(data.imu[k:j])
            k = j
            p = front.on_scan(scan)[1]
            if p is not None:
                packets.append(p)
        t = Task(([], packets), [])
        m = t.m
        way = np.array([p.T_odom_imu[:2, 3] for p in packets])
        state, esdf, origin = t.s._snapshot()
        y, x = np.nonzero(state)
        g = _core.Grid(state, esdf, 0.05, origin)
        here = m.T_map_body()[None, :2, 3]
        t.go(1.0)
        t.s.state = SearchState.EXPLORING

        def step():
            t.t += 0.6
            t.s.state = SearchState.EXPLORING
            t.s.step(t.t)
        print(f"\nhall of {side} x {side} m, robot has walked inside {np.ptp(way[:, 0]):.0f} x {np.ptp(way[:, 1]):.0f} m: known cells within {np.ptp(x) * 0.05:.0f} x {np.ptp(y) * 0.05:.0f} m, "
              f"local map {packets[-1].local.state.shape[1] * 0.05:.0f} m wide, grid {state.shape[1] * 0.05:.0f} x {state.shape[0] * 0.05:.0f} m ({(state != 0).mean():.0%} known); "
              f"cost_to_go {cpu(lambda: _core.cost_to_go(g, here, np.zeros(1, np.float32))):.0f} ms, snapshot {cpu(lambda: t.s._snapshot()):.0f} ms, step of the search while exploring {cpu(step):.0f} ms CPU")
