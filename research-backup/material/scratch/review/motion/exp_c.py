"""C: the mapping process dies while it writes its second or a later autosave."""
import os, shutil, signal, sys, time
import numpy as np
sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review/motion")
from stack import Stack
where = "/tmp/claude-0/s/952302915169/scratchpad/review/motion/autosave_c"
shutil.rmtree(where, ignore_errors=True)
s = Stack("review_motion_c_", "--autosave", where, "--autosave-period", "3")
try:
    s.until("mapping", {"do": "goto", "x": 5.0, "y": 0.5}); s.until("control", {"do": "arm"})
    g, c = where + "/grid.npz", where + "/color.npz"
    t0 = time.monotonic()
    while time.monotonic() - t0 < 60:
        try: a, b = os.stat(g).st_mtime_ns, os.stat(c).st_mtime_ns
        except FileNotFoundError: time.sleep(0.01); continue
        if a > b and os.path.getsize(c) > 0:
            os.kill(s.children()["mapping"], signal.SIGKILL); break
        time.sleep(0.0005)
    k = s.now()
    print(f"killed at {k:.2f}: grid.npz is newer than color.npz by {(a - b) / 1e9:.2f} s")
    with np.load(g) as x, np.load(c) as y: print("stamps", x["stamp"], y["stamp"])
    time.sleep(45)
    for t, l in s.out:
        if t > k - 0.5 and ("mapping" in l or "Error" in l): print(f"{t - k:6.2f} s after the kill  {l}")
    try: print(s.ask("mapping", {"do": "status"}))
    except OSError as e: print("status:", repr(e))
    print("commands since then", [q for q in s.changes(k)][:6])
finally:
    s.close(); shutil.rmtree(where, ignore_errors=True)
