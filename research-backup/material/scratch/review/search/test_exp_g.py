"""A thing at a wall whose other side is mapped too. The map comes from a synthetic walk around a partition wall; MapServer, resolve and ObjectSearch are the real ones."""
import numpy as np
import pytest

from realtime.config import g1
from realtime.runtime.front import FrontEnd
from realtime.runtime.search import SearchState
from realtime.simulation.synthetic import walk
from realtime.simulation.world import World
from realtime.tests.test_search import Task, at, found


@pytest.fixture(scope="module")
def around():
    """The robot walks once around a partition of 2.4 m x 0.12 m at y = 2 and ends where it began, at (0, 0)."""
    w = World(name="hall")
    w.floor(-5, -3, 5, 7).wall(-5, -3, 5, -3).wall(-5, 7, 5, 7).wall(-5, -3, -5, 7).wall(5, -3, 5, 7)
    w.wall(-1.2, 2.0, 1.2, 2.0)
    w.box(3.2, -2.2, 0, 4.2, -1.4, 1.1).box(-4.0, 5.0, 0, -3.5, 6.2, 1.8).cylinder(3.5, 5.5, 0, 0.3, 1.5)
    data = walk(w, 19.5, speed=0.8, turn_rate=0.4, seed=3)
    front, packets, k = FrontEnd(g1.core_config(), session=1.0), [], 0
    for scan in data.scans:
        j = np.searchsorted(data.imu[:, 0], scan.t_end + 0.012)
        front.on_imu(data.imu[k:j])
        k = j
        p = front.on_scan(scan)[1]
        if p is not None:
            packets.append(p)
    return data, packets, None


@pytest.mark.parametrize("gap", [0.05, 0.11, 0.16])
def test_thing_on_the_other_side(around, gap):
    THING = (0.0, 2.06 + gap, -0.7)
    k = Task(around, [("cup", THING, 8)])
    robot = k.m.T_map_body()[:2, 3]
    state, esdf, origin = k.s._snapshot()
    y, x = np.nonzero(state == 2)
    cells = (np.column_stack([x, y]) + 0.5) * 0.05 + origin
    wall = cells[(np.abs(cells[:, 0]) < 1.0) & (np.abs(cells[:, 1] - 2.0) < 0.4)]
    k.go(1.0)
    g = k.m.planner.goal
    print(f"\n--- thing at y = {THING[1]:.2f}, {gap:.2f} m in front of the upper face; robot at {robot.round(2)}, partition in the grid at y = {wall[:, 1].min():.2f} ... {wall[:, 1].max():.2f}")
    print(f"    {k.s.state.value}, standing place {g.position.round(2)}, yaw {g.yaw:.2f} ->", "WRONG SIDE, the wall is between the robot and the thing" if g.position[1] < 2 else "right side")
    if g.position[1] > 2:
        return
    assert k.s.state is SearchState.APPROACHING
    k.go(1.0, "arrived")
    k.go(3.0, "arrived", [])                                         # the pictures show the wall
    print("    after four pictures of the wall: things left in the map", len(k.m.things), "ruled out", [w for _, _, w in k.s.ruled_out], "state", k.s.state.value)
    # Later the robot comes round the wall and sees the thing twelve times.
    k.m.planner.open_frontiers = lambda *a: []
    for n in range(12):
        k.m.things.add(k.t, found("cup"), [at(*THING)], 0)
        k.go(1.0, "explore", [("cup", THING)])
    print("    seen again:", [(int(i), int(v)) for i, v in zip(k.m.things.id, k.m.things.views)], "candidates of the search:", k.s._candidates(0.25), k.s._candidates(0.12, True))
    for n in range(100):
        k.m.planner.exhausted = True
        k.go(1.0, "arrived", [("cup", THING)])
        if k.s.done:
            break
    print("    end:", k.s.state.value)
    for row in k.s.log:
        print("       ", row)
