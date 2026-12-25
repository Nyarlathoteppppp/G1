"""Finding 3 with the real parent program: the mapping process is killed when its autosave directory is half written.
The half-written state is put there by this script (keyframes.npz, graph.json and grid.npz of a newer map, color.npz of the older one,
which is what x3_writer.py shows after a kill between the files). No robot, no adapter, private channel names."""
import sys, os, shutil, time, subprocess, signal
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import *
from pathlib import Path
packets, truth = room_run()
work = Path(HERE) / "x3b"; shutil.rmtree(work, ignore_errors=True); work.mkdir(); os.chdir(work)
cfg = g1.core_config(); PRE = f"rvchk{os.getpid()}_"
m = MapServer(cfg)
for p in packets[:80]: m.on_packet(p)
m.save("a")
for p in packets[80:]: m.on_packet(p)
m.save("b"); m.save("office")
args = [sys.executable, "-m", "realtime.runtime.app", "run", "--prefix", PRE, "--map", "office", "--autosave", "live", "--autosave-period", "1000", "--duration", "26"]
p = subprocess.Popen(args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
try:
    time.sleep(6)
    Path("live").mkdir()
    for f in ("keyframes.npz", "graph.json", "grid.npz", "things.npz"): shutil.copy(f"b/{f}", f"live/{f}")
    shutil.copy("a/color.npz", "live/color.npz"); os.utime("live/color.npz")
    kids = [int(x) for x in subprocess.run(["pgrep", "-P", str(p.pid)], capture_output=True, text=True).stdout.split()]
    mine = [k for k in kids if b"mapping" in Path(f"/proc/{k}/cmdline").read_bytes().split(b"\0")]
    print("mapping process of this test:", len(mine)); os.kill(mine[0], signal.SIGKILL)
    out = p.communicate(timeout=60)[0]
finally:
    if p.poll() is None: p.terminate(); p.wait(20)
    for f in Path("/dev/shm").glob(PRE + "*"): f.unlink()
for l in out.splitlines():
    if l.startswith("[") or "Error" in l: print("  ", l[:150])
