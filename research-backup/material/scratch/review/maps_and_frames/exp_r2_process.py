"""R with the real mapping process: middle of a large hall, sensor dropout > 2 s (new odometry session), restarts as app.run does them."""
import subprocess, sys, os, time, shutil, signal, threading
from pathlib import Path
D = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, D)
from common import *
from realtime.runtime import contract
from realtime.runtime.messages import Report
ps, truth = cached("hall", None)
work = Path(D) / "r"; shutil.rmtree(work, ignore_errors=True); work.mkdir()
PRE = f"rvmf{os.getpid()}h_"; live = work / "live"
ring, report = contract.ring(contract.ODOM, True, PRE), contract.slot(contract.REPORT, True, prefix=PRE)
report.write(Report(0.0).buffer())
stop, session = threading.Event(), [7.0]
def robot():
    k = 0
    while not stop.is_set():
        p = ps[min(k, len(ps) - 1)]; q = ScanPacket.read(p.buffer())
        q.t, q.index, q.session = time.monotonic(), k, session[0]
        q.trajectory = p.trajectory + np.r_[q.t - p.t, np.zeros(13)]
        ring.write(q.buffer()); k += 1; stop.wait(0.1)
th = threading.Thread(target=robot, daemon=True); th.start()
args = [sys.executable, "-m", "realtime.runtime.app", "mapping", "--prefix", PRE, "--autosave", str(live), "--autosave-period", "3"]
t0 = time.monotonic()
p = None
try:
    p = subprocess.Popen(args, stderr=subprocess.PIPE, text=True)
    time.sleep(12.0)
    print(f"{time.monotonic() - t0:5.1f} s: running: {p.poll() is None}, autosave: {(live / 'color.npz').exists()}")
    session[0] = 8.0
    print(f"{time.monotonic() - t0:5.1f} s: the odometry starts anew")
    for n in range(4):
        code = p.wait(25); err = p.stderr.read().strip().splitlines()[-1:]
        print(f"{time.monotonic() - t0:5.1f} s: mapping ended with code {code}: {err}")
        time.sleep(0.5)
        p = subprocess.Popen(args + ["--map", str(live)], stderr=subprocess.PIPE, text=True)
except subprocess.TimeoutExpired:
    print("keeps running")
finally:
    stop.set(); th.join()
    if p is not None and p.poll() is None: p.kill(); p.wait()
    ring.close(); report.close()
    for f in Path("/dev/shm").glob(PRE + "*"): f.unlink()
