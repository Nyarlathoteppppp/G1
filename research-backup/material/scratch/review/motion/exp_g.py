"""G: `find`, and `cancel` a moment later, through the request socket of the mapping process. No camera; the detector has not answered yet."""
import os, sys, threading, time
import numpy as np
sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review/motion")
from stack import walk
from realtime.simulation import world
from realtime.config import g1
from realtime.runtime import contract
from realtime.runtime.front import FrontEnd
from realtime.runtime.links import ask
from realtime.runtime.messages import Guidance
from realtime.runtime.processes import Mapping
class Slow:                                     # a detector that needs some seconds for its first answer, like OWLv2 on a CPU
    busy = False
    def submit(self, *a): return False
    def poll(self): return None
P = "review_motion_g_"
data = walk(world.office(), 5.0, speed=0.5, stand=1000.0, seed=3, points=8000)
front, packets, k = FrontEnd(g1.core_config(), session=1.0), [], 0
for scan in data.scans:
    j = np.searchsorted(data.imu[:, 0], scan.t_end + 0.012)
    front.on_imu(data.imu[k:j]); k = j
    p = front.on_scan(scan)[1]
    if p is not None: packets.append(p)
odom = contract.ring(contract.ODOM, True, P)
m = Mapping(g1.core_config(), prefix=P, detector=Slow())
stop = threading.Event(); t = threading.Thread(target=m.run, args=(stop,)); t.start()
def sensors():
    while not stop.wait(0.1):
        packets[-1].t = time.monotonic(); odom.write(packets[-1].buffer())
threading.Thread(target=sensors, daemon=True).start(); time.sleep(1.0)
s = contract.slot(contract.GUIDANCE, prefix=P)
def show(text):
    g = Guidance.read(s.read()[1]); q = m.map.search
    print(f"{time.monotonic() - t0:5.1f} s {text:34s} search {q and q.state.value}, goal {g.goal and (g.goal.id, 'explore' if g.goal.position is None else g.goal.position.tolist())}, route of {0 if g.path is None else len(g.path)} points", flush=True)
try:
    for wait in (1.0, 0.0):
        t0 = time.monotonic()
        print("find   ->", ask("mapping", {"do": "find", "phrase": "red bakpack"}, 2.0, P)); time.sleep(wait)
        print("cancel ->", ask("mapping", {"do": "cancel"}, 2.0, P)); time.sleep(0.4); show("after the cancel")
        time.sleep(7.0); show("7 s later")
        print("cancel ->", ask("mapping", {"do": "cancel"}, 2.0, P)); time.sleep(0.8); show("after a second cancel")
finally:
    stop.set(); t.join(); m.close(); s.close(); odom.close()
    for f in os.listdir("/dev/shm"):
        if f.startswith(P): os.unlink("/dev/shm/" + f)
