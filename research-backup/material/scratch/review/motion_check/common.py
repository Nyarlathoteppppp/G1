"""Real `Mapping` object, real shared memory and sockets under an own prefix, synthetic scans of a standing robot."""
import os, sys, threading, time
import numpy as np
from realtime.config import g1
from realtime.runtime import contract
from realtime.runtime.front import FrontEnd
from realtime.runtime.links import ask
from realtime.runtime.messages import Guidance, ScanPacket
from realtime.runtime.processes import Mapping
from realtime.simulation.synthetic import walk
from realtime.simulation.world import World

P = f"mchk{os.getpid()}_"

def room():
    w = World(name="room")
    w.floor(-4, -3, 14, 4).wall(-4, -3, 14, -3).wall(-4, 4, 14, 4).wall(-4, -3, -4, 4).wall(14, -3, 14, 4)
    w.box(2, -2.2, 0, 3, -1.4, 1.1).box(6, 2.0, 0, 6.5, 3.2, 1.8).cylinder(9, -1.6, 0, 0.3, 1.5)
    return w

def packets(duration=6.0, session=1.0, speed=0.5, stand=1000.0, seed=3, points=5000):
    d = walk(room(), duration, speed=speed, stand=stand, seed=seed, points=points)
    f, out, k = FrontEnd(g1.core_config(), session=session), [], 0
    for s in d.scans:
        j = np.searchsorted(d.imu[:, 0], s.t_end + 0.012)
        f.on_imu(d.imu[k:j]); k = j
        p = f.on_scan(s)[1]
        if p is not None: out.append(p)
    return out, f

class Odom:
    def __init__(self, prefix=P): self.ring = contract.ring(contract.ODOM, True, prefix)
    def write(self, p): self.ring.write(p.buffer(), p.t)
    def close(self): self.ring.close()

class Runner:
    """Runs Mapping.run in a thread, as the process does."""
    def __init__(self, m):
        self.m, self.stop, self.error = m, threading.Event(), None
        self.t = threading.Thread(target=self.go, daemon=True); self.t.start()
    def go(self):
        try: self.m.run(self.stop)
        except BaseException as e: self.error = e
    def end(self): self.stop.set(); self.t.join(30)

def feed(odom, ps, period=0.1, stop=None):
    for p in ps:
        if stop is not None and stop.is_set(): return
        odom.write(p); time.sleep(period)

def say(to, message, timeout=2.0, prefix=P):
    try: return ask(to, message, timeout, prefix)
    except (OSError, TimeoutError) as e: return f"{type(e).__name__}: {e}"

def clean(prefix=P):
    for f in os.listdir("/dev/shm"):
        if f.startswith(prefix): os.unlink("/dev/shm/" + f)
