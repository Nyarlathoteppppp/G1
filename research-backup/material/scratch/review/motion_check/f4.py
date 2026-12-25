"""Finding 4: SIGTERM to the parent of `app run` alone. Orphan candidate: SIGKILL of the parent. Own prefix, synthetic sensors of a standing robot."""
import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review/motion_check")
import os, signal, time
import numpy as np
from stack2 import Stack
P = f"mchkg{os.getpid()}_"
def alive(pid):
    try: return open(f"/proc/{pid}/stat").read().rsplit(")", 1)[1].split()[0] != "Z"
    except OSError: return False
def moving(s, since): return [x for x in s.trace if x[0] >= since and x[1] == "active" and max(map(abs, x[2:])) > 1e-3]
for how in ("SIGTERM", "SIGKILL"):
    s = Stack(P + how[3:].lower() + "_"); kids = {}
    try:
        s.until("mapping", {"do": "status"}); time.sleep(4.0)
        print(f"--- {how} to the parent only"); print("  goto ->", s.until("mapping", {"do": "goto", "x": 12.0, "y": 0.0}), " arm ->", s.until("control", {"do": "arm"}))
        time.sleep(3.0); kids = s.children(); t0 = s.now()
        print(f"  [{t0:.2f}] movements in the last second: {len(moving(s, t0 - 1.0))}, last command {s.trace[-1][1:]}; children {kids}", flush=True)
        os.kill(s.process.pid, getattr(signal, how))
        gone, end = {}, time.monotonic() + (15.0 if how == "SIGTERM" else 12.0)
        while time.monotonic() < end:
            for n, pid in kids.items():
                if n not in gone and not alive(pid): gone[n] = round(s.now() - t0, 2)
            if "parent" not in gone and s.process.poll() is not None: gone["parent"] = round(s.now() - t0, 2)
            if how == "SIGTERM" and len(gone) == len(kids) + 1: break
            time.sleep(0.01)
        m = moving(s, t0)
        way = sum(float(np.hypot(a[2], a[3])) * min(0.1, b[0] - a[0]) for a, b in zip(m, m[1:]))
        print(f"  processes that ended, seconds after the signal: {gone}")
        print(f"  movements after the signal: {len(m)}, last one {m[-1][0] - t0:.2f} s after it, commanded way {way:.2f} m" if m else "  no movement after the signal")
        if how == "SIGKILL":
            still = {n: alive(p) for n, p in kids.items()}
            print(f"  12 s later: alive {still}, movements in the last second {len(moving(s, s.now() - 1.0))}")
            try: print("  requests still answered:", s.ask("control", {"do": "disarm"}))
            except Exception as e: print("  ", repr(e))
            if alive(kids["mapping"]):
                os.kill(kids["mapping"], signal.SIGKILL); time.sleep(4.0)
                print("  mapping killed, 4 s later restarted by nobody:", s.children() or "no new process", "| mapping answers:", end=" ")
                try: print(s.ask("mapping", {"do": "status"}, 0.5).get("ok"))
                except Exception as e: print(repr(e))
    finally:
        for n, pid in kids.items():
            if alive(pid): os.kill(pid, signal.SIGTERM)
        time.sleep(0.5)
        for n, pid in kids.items():
            if alive(pid): time.sleep(2.0); alive(pid) and os.kill(pid, signal.SIGKILL)
        s.close()
