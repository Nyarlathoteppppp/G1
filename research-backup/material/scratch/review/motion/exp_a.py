"""A: a request that reaches a restarted mapping process before its first odometry packet."""
import sys, threading, time
import numpy as np
from realtime.config import g1
from realtime.runtime import contract
from realtime.runtime.front import FrontEnd
from realtime.runtime.processes import Mapping
from realtime.runtime.links import ask
from realtime.runtime.messages import Guidance
from realtime.simulation.synthetic import walk
from realtime.simulation.world import World

P = "review_motion_a_"
w = World(name="room")
w.floor(-4, -3, 14, 4).wall(-4, -3, 14, -3).wall(-4, 4, 14, 4).wall(-4, -3, -4, 4).wall(14, -3, 14, 4)
w.box(2, -2.2, 0, 3, -1.4, 1.1).box(6, 2.0, 0, 6.5, 3.2, 1.8).cylinder(9, -1.6, 0, 0.3, 1.5)
data = walk(w, 6.0, speed=0.7, seed=3)
front, packets, k = FrontEnd(g1.core_config(), session=1.0), [], 0
for scan in data.scans:
    j = np.searchsorted(data.imu[:, 0], scan.t_end + 0.012)
    front.on_imu(data.imu[k:j]); k = j
    p = front.on_scan(scan)[1]
    if p is not None: packets.append(p)
print("packets", len(packets))
odom = contract.ring(contract.ODOM, True, P)

def request(m, message):
    """ask() from another thread while this one runs the process loop once."""
    out = {}
    t = threading.Thread(target=lambda: out.update(ask("mapping", message, 2.0, P)))
    t.start(); time.sleep(0.05); m.step(); t.join()
    return out

def life(first_packets):
    m = Mapping(g1.core_config(), prefix=P)
    for p in first_packets:
        odom.write(p.buffer()); m.step()
    return m

try:
    for what in ({"do": "cancel"}, {"do": "goto", "x": 0.0, "y": -1.0}):
        m = Mapping(g1.core_config(), prefix=P)
        for p in packets[:12]:
            odom.write(p.buffer()); m.step()
        print("goto  ->", request(m, {"do": "goto", "x": 5.0, "y": 0.5}))
        m._next_background = 0; m.step()
        g = Guidance.read(contract.slot(contract.GUIDANCE, prefix=P).read()[1])
        print("  guidance written: goal", g.goal and g.goal.position[:2], "path", None if g.path is None else len(g.path))
        # the process dies (kill -9): no cancel, nothing closed; the socket file stays
        m.inbox._socket.close()
        n = Mapping(g1.core_config(), prefix=P)                      # what the parent starts again
        print("request to the new process before the first packet:", what["do"], "->", request(n, what), "planner.goal now", n.map.planner.goal)
        for p in packets[12:16]:
            odom.write(p.buffer()); n._next_background = 0; n.step()
        g = Guidance.read(contract.slot(contract.GUIDANCE, prefix=P).read()[1])
        print("  after the next packets: goal", g.goal and (g.goal.id, g.goal.position[:2]), "path", None if g.path is None else len(g.path), "session", g.session)
        n.close()
finally:
    odom.close()
