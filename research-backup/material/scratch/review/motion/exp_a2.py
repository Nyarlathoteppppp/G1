"""A2: real mapping process, killed while it has a goal; `cancel` is repeated until it is answered with ok."""
import json, os, signal, subprocess, sys, threading, time
import numpy as np
from realtime.config import g1
from realtime.runtime import contract
from realtime.runtime.front import FrontEnd
from realtime.runtime.links import ask
from realtime.runtime.messages import Guidance
from realtime.simulation.synthetic import walk
from realtime.simulation.world import World

P, period = "review_motion_a2_", float(sys.argv[1])
w = World(name="room")
w.floor(-4, -3, 14, 4).wall(-4, -3, 14, -3).wall(-4, 4, 14, 4).wall(-4, -3, -4, 4).wall(14, -3, 14, 4)
w.box(2, -2.2, 0, 3, -1.4, 1.1).box(6, 2.0, 0, 6.5, 3.2, 1.8).cylinder(9, -1.6, 0, 0.3, 1.5)
data = walk(w, 4.0, speed=0.3, seed=3)
odom = contract.ring(contract.ODOM, True, P)
stop = threading.Event()
def control():
    """The odometry of the control process: live time stamps, the robot stands at the end of the short walk."""
    front, k = FrontEnd(g1.core_config(), session=1.0), 0
    last = None
    for scan in data.scans:
        j = np.searchsorted(data.imu[:, 0], scan.t_end + 0.012)
        front.on_imu(data.imu[k:j]); k = j
        p = front.on_scan(scan)[1]
        if p is not None: last = p
    while not stop.is_set():
        last.t = time.monotonic(); odom.write(last.buffer()); time.sleep(0.1)
threading.Thread(target=control, daemon=True).start()
def start():
    return subprocess.Popen([sys.executable, "-m", "realtime.runtime.app", "mapping", "--prefix", P, "--viewer", "--port", "18931"])
def until(message, timeout=40.0):
    t0, n, err = time.monotonic(), 0, ""
    while time.monotonic() - t0 < timeout:
        n += 1
        try:
            a = ask("mapping", message, 2.0, P)
            if a.get("ok"): return a, n, time.monotonic() - t0
            err = a
        except (OSError, TimeoutError) as e: err = repr(e)
        time.sleep(period)
    raise SystemExit(f"never: {err}")
def guidance():
    g = Guidance.read(contract.slot(contract.GUIDANCE, prefix=P).read()[1])
    return None if g.goal is None else (g.goal.id, g.goal.position[:2].tolist()), None if g.path is None else len(g.path), g.session
m = start()
try:
    time.sleep(6.0)
    for trial in range(int(sys.argv[2])):
        print("goto  ", until({"do": "goto", "x": 3.0, "y": 0.5})[0], end="  "); time.sleep(0.6); print("guidance", guidance())
        m.send_signal(signal.SIGKILL); m.wait(); time.sleep(0.3)
        m = start()
        a, n, dt = until({"do": "cancel"})
        print(f"cancel {a} at attempt {n}, {dt:.2f} s after the restart", end="  "); time.sleep(1.5); print("guidance 1.5 s later", guidance(), flush=True)
        until({"do": "cancel"}); time.sleep(0.5)
finally:
    m.terminate(); m.wait(10); stop.set(); time.sleep(0.2); odom.close()
    for f in os.listdir("/dev/shm"):
        if f.startswith(P): os.unlink("/dev/shm/" + f)
