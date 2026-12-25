"""Shared helpers: packets of a synthetic walk, cached; everything imports the frozen copy."""
import os, sys, pickle, time
import numpy as np
from dataclasses import replace
from realtime.config import g1
from realtime.geometry import inv, make, rot, transform, yaw_of
from realtime.runtime.front import FrontEnd
from realtime.runtime.map_server import MapServer
from realtime.runtime.messages import Goal, Guidance, ScanPacket
from realtime.simulation.synthetic import walk
from realtime.simulation.world import World

HERE = os.path.dirname(os.path.abspath(__file__))


def room():
    w = World(name="room")
    w.floor(-4, -3, 14, 4).wall(-4, -3, 14, -3).wall(-4, 4, 14, 4).wall(-4, -3, -4, 4).wall(14, -3, 14, 4)
    w.box(2, -2.2, 0, 3, -1.4, 1.1).box(6, 2.0, 0, 6.5, 3.2, 1.8).cylinder(9, -1.6, 0, 0.3, 1.5).box(11.5, 1.0, 0, 12.4, 1.8, 0.8)
    return w


def packets_of(data, session=1.0):
    front, packets, k = FrontEnd(g1.core_config(), session=session), [], 0
    for scan in data.scans:
        j = np.searchsorted(data.imu[:, 0], scan.t_end + 0.012)
        front.on_imu(data.imu[k:j])
        k = j
        packet = front.on_scan(scan)[1]
        if packet is not None:
            packets.append(packet)
    truth = {round(s.t_end, 3): T for s, T in zip(data.scans, data.truth)}
    return packets, truth


def cached(name, make_fn):
    f = os.path.join(HERE, f"cache_{name}.pkl")
    if not os.path.exists(f):
        packets, truth = make_fn()
        with open(f, "wb") as h:
            pickle.dump(([p.buffer() if not isinstance(p.buffer(), np.ndarray) else np.asarray(p.buffer()).tobytes() for p in packets], truth), h)
    with open(f, "rb") as h:
        raw, truth = pickle.load(h)
    return [ScanPacket.read(np.frombuffer(b, np.uint8) if isinstance(b, bytes) else b) for b in raw], truth


def room_run():
    return cached("room", lambda: packets_of(walk(room(), 16.0, speed=0.7, seed=3)))


def shifted(packets, session, D, dt):
    """The same walk as another session: later, and with another odometry origin."""
    out = []
    for p in packets:
        q = ScanPacket.read(p.buffer())
        q.t, q.session = p.t + dt, session
        q.T_odom_imu = D @ p.T_odom_imu
        tr = p.trajectory.copy()
        q.trajectory = tr
        out.append(q)
    return out


def feed(server, packets, start=0.0, every=2):
    for k, p in enumerate(packets):
        server.on_packet(p)
        if k % every == 0:
            server.background(start + p.t)
    return server
