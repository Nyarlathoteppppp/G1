"""A, parent: when does the directory hold files of two saves, and what does a restarted mapping process do then?"""
import subprocess, sys, os, time, shutil, signal
from pathlib import Path
D = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, D)
from common import *
copies = int(sys.argv[1])
work = Path(D) / "a"; shutil.rmtree(work, ignore_errors=True); work.mkdir()
out = work / "live"
names = ("keyframes.npz", "graph.json", "grid.npz", "things.npz", "color.npz")
def start(rounds): return subprocess.Popen([sys.executable, str(Path(D) / "exp_a_saver.py"), str(out), str(copies), str(rounds)], stdout=subprocess.PIPE, text=True)
def stamps(): return {n: (out / n).stat().st_mtime_ns if (out / n).exists() else 0 for n in names}
p = start(2)
seen, last = [], {n: 0 for n in names}
while p.poll() is None:
    s = stamps()
    for n in names:
        if s[n] != last[n]: seen.append((time.time(), n))
    last = s; time.sleep(0.01)
print(p.stdout.read())
second = seen[len(names):]
t0 = second[0][0]
print("second save, files replaced at", [(n, round(t - t0, 2)) for t, n in second])
print("size", {n: round((out / n).stat().st_size / 1e6, 1) for n in names})
# now kill it while the third save is under way
shutil.copytree(out, work / "before")
p = start(2)
first = stamps(); done = False
while p.poll() is None and not done:
    time.sleep(0.005)
    s = stamps()
    if s["color.npz"] != first["color.npz"]:     # the first save of this process is complete
        base = s
        while p.poll() is None:
            s = stamps()
            if s["keyframes.npz"] != base["keyframes.npz"]:
                time.sleep(0.3); p.send_signal(signal.SIGKILL); p.wait(); done = True; break
            time.sleep(0.005)
print("killed inside the second save:", done, " leftovers:", sorted(x.name for x in out.iterdir()))
try:
    MapServer.load(g1.core_config(), out); print("loads")
except Exception as e:
    print("load:", type(e).__name__, str(e)[-60:])
