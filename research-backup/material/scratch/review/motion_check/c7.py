"""Finding 7: a process killed while it writes a map, and two writers in one directory."""
import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review/motion_check")
from common import *
import shutil, signal, subprocess, traceback
from pathlib import Path
from realtime.runtime.map_server import MapServer
from realtime.runtime.stored import StoredMap
W = Path("/tmp/claude-0/s/952302915169/scratchpad/review/motion_check/maps"); shutil.rmtree(W, ignore_errors=True); W.mkdir()
cfg = g1.core_config()
ps, _ = packets(16.0, speed=0.7, stand=1.0, points=8000)
m = MapServer(cfg)
for k, p in enumerate(ps[:60]):
    m.on_packet(p)
    if k % 2 == 0: m.background(p.t)
first = m.storage(W / "live"); first()
for k, p in enumerate(ps[60:]):
    m.on_packet(p)
    if k % 2 == 0: m.background(p.t)
t = time.perf_counter(); m.storage(W / "full")(); T = time.perf_counter() - t
print(f"packets {len(ps)}, voxels {len(m.color)}, keyframes {len(m.backend.keyframes)}, one write takes {T:.2f} s, load {os.getloadavg()[0]:.1f}")
def check(d):
    try: s = StoredMap.load(d, cfg.color, cfg.backend); return f"ok, {len(s[0].color)} voxels"
    except Exception as e: return f"{type(e).__name__}: {str(e)[-60:]}"
print("first state:", check(W / "live"))
res = []
n = 12
for i in range(n):
    d = W / f"k{i}"; shutil.copytree(W / "live", d)
    write = m.storage(d)
    pid = os.fork()
    if pid == 0:
        try: write()
        finally: os._exit(0)
    time.sleep(T * (i + 0.5) / n); os.kill(pid, signal.SIGKILL); os.waitpid(pid, 0)
    res.append((round((i + 0.5) / n, 2), check(d)))
for r in res: print("  killed at", r[0], "of the write ->", r[1])
bad = next((W / f"k{i}" for i, r in enumerate(res) if "mixture" in r[1]), None)
if bad:
    a = [sys.executable, "-m", "realtime.runtime.app", "mapping", "--prefix", P, "--map", str(bad), "--autosave", str(bad)]
    for _ in range(2):
        r = subprocess.run(a, capture_output=True, text=True, timeout=60); print("  app mapping --map", bad.name, "-> exit code", r.returncode, "|", r.stderr.strip().splitlines()[-1][:160])
print("--- two writers in one directory (autosave thread and `save` request / --save)")
for part in (0.0, 0.1, 0.3, 0.6, 0.9):
    d = W / f"w{part}"; shutil.copytree(W / "live", d)
    err = []
    def go(w, tag):
        try: w()
        except Exception as e: err.append(f"{tag}: {type(e).__name__}: {str(e)[-70:]}")
    a, b = m.storage(d), m.storage(d)
    t1 = threading.Thread(target=go, args=(a, "autosave")); t1.start(); time.sleep(part * T); go(b, "save"); t1.join()
    print(f"  second write {part:.1f} of a write later -> {check(d)}; errors {err}")
shutil.rmtree(W); clean()
