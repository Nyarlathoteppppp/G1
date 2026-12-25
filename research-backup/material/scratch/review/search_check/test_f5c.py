"""Finding 5: which walk makes the grid 82 m wide? Two snapshots of the real grid with the robot in two places."""
import numpy as np

from realtime.geometry import make
from realtime.tests.conftest import run  # noqa: F401
from realtime.tests.test_search import Task


def test_grid(run):
    for span in (0, 10, 20, 30, 35, 40):
        k = Task(run, [])
        g, p = k.m.grid, k.m.packet
        for d in (0.0, span):
            g.snapshot(g.make_patch(-1, p.local, p.T_odom_imu, compress=False), make(None, [d, d, 0.0]) @ k.m.backend.T_map_odom)
        print(f"\nrobot has searched at two places {span} m apart in x and y -> grid {g.state.shape[1] * g.cell:.0f} x {g.state.shape[0] * g.cell:.0f} m", end="")
