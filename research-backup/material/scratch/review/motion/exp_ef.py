"""E: a goto that the client was told has failed. F: goto with odd coordinates."""
import json, os, resource, shutil, sys, threading, time, traceback
import numpy as np
from realtime import _core
from realtime.config import g1
from realtime.runtime import contract
from realtime.runtime.front import FrontEnd
from realtime.runtime.links import ask
from realtime.runtime.messages import Guidance
from realtime.runtime.processes import Mapping
sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review/motion")
from stack import room, walk
resource.setrlimit(resource.RLIMIT_AS, (6 << 30, 6 << 30))
P, here = "review_motion_e_", "/tmp/claude-0/s/952302915169/scratchpad/review/motion/"
data = walk(room(), 5.0, speed=0.5, stand=1000.0, seed=3, points=12000)
front, packets, k = FrontEnd(g1.core_config(), session=1.0), [], 0
for scan in data.scans:
    j = np.searchsorted(data.imu[:, 0], scan.t_end + 0.012)
    front.on_imu(data.imu[k:j]); k = j
    p = front.on_scan(scan)[1]
    if p is not None: packets.append(p)
odom = contract.ring(contract.ODOM, True, P)
def feed(m, n=3):
    for _ in range(n):
        packets[-1].t = time.monotonic(); odom.write(packets[-1].buffer()); m._next_background = 0; m.step()
def cli(message, timeout=2.0):
    """What `realtime.runtime.app` does with a request."""
    try: return ask("mapping", message, timeout, P)
    except (OSError, TimeoutError) as e: return f"no answer from the mapping process: {e}"

if "e" in sys.argv[1]:
    m = Mapping(g1.core_config(), prefix=P); feed(m)
    n, rng = 1_000_000, np.random.default_rng(0)
    x = rng.uniform(-30, 30, (n, 3)).astype(np.float32); x[:, 2] = rng.uniform(5, 8, n)
    m.map.color.load(x, rng.random((n, 3), np.float32) * 255, rng.random(n, np.float32), rng.integers(1, 200, n).astype(np.int32), rng.integers(0, 9, n).astype(np.int32), np.zeros(n, np.int32))
    print("map with", len(m.map.color), "voxels (made up)")
    stop = threading.Event(); t = threading.Thread(target=m.run, args=(stop,)); t.start()
    def sensors():
        while not stop.wait(0.1):
            packets[-1].t = time.monotonic(); odom.write(packets[-1].buffer())
    threading.Thread(target=sensors, daemon=True).start(); time.sleep(0.5)
    out = {}
    t0 = time.monotonic()
    a = threading.Thread(target=lambda: out.update(save=cli({"do": "save", "path": here + "map_e"}, 60.0), end=time.monotonic() - t0)); a.start(); time.sleep(0.3)
    print(f"{time.monotonic() - t0:5.2f} s goto 3 0.5 ->", cli({"do": "goto", "x": 3.0, "y": 0.5}), f"({time.monotonic() - t0:.2f} s)")
    print("        guidance now: goal", Guidance.read(contract.slot(contract.GUIDANCE, prefix=P).read()[1]).goal)
    a.join(); time.sleep(0.6)
    g = Guidance.read(contract.slot(contract.GUIDANCE, prefix=P).read()[1])
    print(f"        save took {out['end']:.2f} s {out['save']}; afterwards guidance: goal", g.goal, "path", None if g.path is None else len(g.path), "| lost scans", m.odom.channel.lost)
    stop.set(); t.join(); m.close(); shutil.rmtree(here + "map_e", ignore_errors=True)
if "f" in sys.argv[1]:
    for x, y in ((float("nan"), 0.0), (float("inf"), 0.0), (1e4, 1e4), (1e5, 1e5), (1e19, 0.0)):
        m = Mapping(g1.core_config(), prefix=P); feed(m)
        m.map.planner.go_to([5.0, 0.5]); feed(m, 1)
        t = threading.Thread(target=lambda: out.append(cli({"do": "goto", "x": x, "y": y}))); out = []; t.start(); time.sleep(0.05)
        rss = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss; t0 = time.monotonic()
        try: m.step(); feed(m, 1); e = "no exception"
        except BaseException as err: e = f"process ends with {type(err).__name__}: {str(err)[:150]}"
        t.join()
        print(f"goto {x} {y}: answer {out[0]} -> {e} ({time.monotonic() - t0:.1f} s, +{(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss - rss) / 1024:.0f} MB)")
        g = Guidance.read(contract.slot(contract.GUIDANCE, prefix=P).read()[1])
        print("     guidance left behind for the next process: goal", None if g.goal is None else (g.goal.id, g.goal.position[:2].tolist()), flush=True)
        m.inbox.close(); del m
odom.close()
for f in os.listdir("/dev/shm"):
    if f.startswith(P): os.unlink("/dev/shm/" + f)
