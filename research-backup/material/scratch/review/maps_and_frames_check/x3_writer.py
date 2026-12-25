"""Findings 3 and 7: a writer that ends between two files, and two writers of one directory."""
import sys, os, shutil, time, threading, traceback
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import *
from pathlib import Path
import realtime.runtime.stored as stored
packets, truth = room_run()
work = Path(HERE) / "x3"; shutil.rmtree(work, ignore_errors=True); work.mkdir(); os.chdir(work)
cfg = g1.core_config()
class Killed(BaseException): pass
def load(p):
    try: return f"loads, {len(MapServer.load(cfg, p).stored[0].backend.keyframes)} keyframes"
    except Exception as e: return f"{type(e).__name__}: {str(e)[:90]}"
m = MapServer(cfg)
for p in packets[:80]: m.on_packet(p)
m.save("live"); print("first autosave:", len(m.backend.keyframes), "keyframes,", load("live"))
shutil.copytree("live", "good")
for p in packets[80:]: m.on_packet(p)
real = np.savez_compressed
print("== 3: the second autosave ends (as with SIGKILL) while it writes the file number k")
import realtime.mapping.backend as be
for k in range(4):
    shutil.rmtree("live"); shutil.copytree("good", "live"); n = [0]
    def saver(f, *a, **kw):
        if n[0] == k:
            open(f, "wb").write(b"half"); raise Killed
        n[0] += 1; real(f, *a, **kw)
    np.savez_compressed = saver
    try: m.save("live")
    except Killed: pass
    np.savez_compressed = real
    print(f"   k={k}: files", sorted(x.name for x in Path("live").iterdir()), "->", load("live"))
print("== the time during which the directory is in that state, this map:", len(m.color), "voxels")
t = {}; keep = Path.replace
def rep(self, target): r = keep(self, target); t[Path(target).name] = time.perf_counter(); return r
Path.replace = rep
for i in range(3):
    t.clear(); a = time.perf_counter(); m.save("live"); b = time.perf_counter()
    print("   ", {k: round(v - a, 3) for k, v in t.items()}, "end", round(b - a, 3))
Path.replace = keep
print("== 7: `save live` while the autosave thread writes live")
for delay in (0.0, 0.02, 0.05, 0.1, 0.15, 0.2, 0.3):
    out = []
    def run(w, name):
        try: w()
        except BaseException as e: out.append(f"{name}: {type(e).__name__}: {str(e)[:70]}")
    w = m.storage("live"); th = threading.Thread(target=run, args=(w, "autosave thread")); th.start()
    time.sleep(delay); run(lambda: m.save("live"), "save request"); th.join()
    print(f"   {delay:.2f} s later:", out or "no error", "| directory:", load("live"))
