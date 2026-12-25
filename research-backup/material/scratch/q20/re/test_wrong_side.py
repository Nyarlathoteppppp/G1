"""Finding 2 end to end: map from simulated scans of a walk around a partition of 0.12 m, real MapServer, resolver and search. The thing hangs on the far face."""
import numpy as np
import pytest

from realtime.config import g1
from realtime.runtime.front import FrontEnd
from realtime.simulation.synthetic import walk
from realtime.simulation.world import World
from realtime.tests.test_search import Task


@pytest.fixture(scope="module")
def around():
    w = World(name="hall")
    w.floor(-5, -3, 5, 7).wall(-5, -3, 5, -3).wall(-5, 7, 5, 7).wall(-5, -3, -5, 7).wall(5, -3, 5, 7)
    w.wall(-1.4, 2.0, 1.4, 2.0)
    w.box(3.2, -2.2, 0, 4.2, -1.4, 1.1).box(-4.0, 5.0, 0, -3.5, 6.2, 1.8)
    data = walk(w, 19.5, speed=0.8, turn_rate=0.4, seed=11)
    front, packets, k = FrontEnd(g1.core_config(), session=1.0), [], 0
    for scan in data.scans:
        j = np.searchsorted(data.imu[:, 0], scan.t_end + 0.012)
        front.on_imu(data.imu[k:j])
        k = j
        p = front.on_scan(scan)[1]
        if p is not None:
            packets.append(p)
    return data, packets, None


def test_far_face(around):
    for gap in (0.05, 0.09, 0.14):
        thing = (0.1, 2.06 + gap, -0.5)
        k = Task(around, [("cup", thing, 8), ("sofa", (0.1, -2.5, -0.5), 3)])
        i = k.m.things.get(1)
        k.m.things.side[i] = [0.5, 0.866]            # seen from the far side, 30 degrees off the normal
        k.go(1.0)
        g = k.m.planner.goal
        print(f"\nthing {gap:.2f} m in front of the upper face (y = 2.06), robot at {k.m.T_map_body()[:2, 3].round(2)}: {k.s.state.value}, standing place {g.position.round(2)} ->",
              "behind the wall" if g.position[1] < 2 else "right side", end="")
        if g.position[1] < 2:
            k.go(1.0, "arrived"), k.go(3.0, "arrived", [])
            print("; four pictures of the wall later:", [w for _, _, w in k.s.ruled_out], "things left", [int(i) for i in k.m.things.id], end="")
    print()
