"""S: `--save DIR --autosave DIR`: the end of the program falls into an autosave. What `app.mapping` does after `m.run(stop)`."""
import os, shutil, sys, time, traceback
import numpy as np
sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review/motion")
from stack import room, walk
from realtime.config import g1
from realtime.runtime import contract
from realtime.runtime.front import FrontEnd
from realtime.runtime.map_server import MapServer
from realtime.runtime.processes import Mapping
P, d = "review_motion_s_", "/tmp/claude-0/s/952302915169/scratchpad/review/motion/map_s"
data = walk(room(), 5.0, speed=0.5, stand=1000.0, seed=3, points=8000)
front, packets, k = FrontEnd(g1.core_config(), session=1.0), [], 0
for scan in data.scans:
    j = np.searchsorted(data.imu[:, 0], scan.t_end + 0.012)
    front.on_imu(data.imu[k:j]); k = j
    p = front.on_scan(scan)[1]
    if p is not None: packets.append(p)
odom = contract.ring(contract.ODOM, True, P)
bad = {}
for trial, wait in enumerate((0.0, 0.05, 0.2, 0.5, 1.0, 2.0)):
    shutil.rmtree(d, ignore_errors=True)
    m = Mapping(g1.core_config(), prefix=P, autosave=d)
    for p in packets[:6]:
        odom.write(p.buffer()); m.step()
    n, rng = 200_000, np.random.default_rng(0)
    x = rng.uniform(-30, 30, (n, 3)).astype(np.float32); x[:, 2] = rng.uniform(5, 8, n)
    m.map.color.load(x, rng.random((n, 3), np.float32) * 255, rng.random(n, np.float32), rng.integers(1, 200, n).astype(np.int32), rng.integers(0, 9, n).astype(np.int32), np.zeros(n, np.int32))
    m.map.save(d)                                   # an earlier autosave, complete
    m._next_save = 0.0; m.step(); assert m._saving.is_alive()
    time.sleep(wait)                                # now the program is told to end
    try: m.map.save(d); r = "saved"
    except Exception as e: r = f"{type(e).__name__}: {e}"
    m.close()
    try: MapServer.load(g1.core_config(), d); l = "loads"
    except Exception as e: l = f"does not load: {type(e).__name__}: {str(e)[-60:]}"
    print(f"end {wait:.2f} s after the start of an autosave: final save -> {r[:150]}; directory afterwards {l}; files {sorted(os.listdir(d))}", flush=True)
odom.close(); shutil.rmtree(d, ignore_errors=True)
for f in os.listdir("/dev/shm"):
    if f.startswith(P): os.unlink("/dev/shm/" + f)
