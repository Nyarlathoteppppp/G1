"""What several test files share."""
import numpy as np
import pytest

from realtime.config import g1
from realtime.runtime.front import FrontEnd
from realtime.simulation.synthetic import walk
from realtime.simulation.world import World


@pytest.fixture(scope="session")
def run():
    """A walk of 16 s through a room with some furniture, as packets of the control half."""
    w = World(name="room")
    w.floor(-4, -3, 14, 4).wall(-4, -3, 14, -3).wall(-4, 4, 14, 4).wall(-4, -3, -4, 4).wall(14, -3, 14, 4)
    w.box(2, -2.2, 0, 3, -1.4, 1.1).box(6, 2.0, 0, 6.5, 3.2, 1.8).cylinder(9, -1.6, 0, 0.3, 1.5).box(11.5, 1.0, 0, 12.4, 1.8, 0.8)
    data = walk(w, 16.0, speed=0.7, seed=3)
    front, packets, k = FrontEnd(g1.core_config(), session=1.0), [], 0
    for scan in data.scans:
        j = np.searchsorted(data.imu[:, 0], scan.t_end + 0.012)
        front.on_imu(data.imu[k:j])
        k = j
        packet = front.on_scan(scan)[1]
        if packet is not None:
            packets.append(packet)
    truth = {round(s.t_end, 3): T for s, T in zip(data.scans, data.truth)}
    assert len(packets) > 90
    return data, packets, truth


def feed(server, packets, start=0.0):
    for k, p in enumerate(packets):
        server.on_packet(p)
        if k % 2 == 0:
            server.background(start + p.t)
    return server
