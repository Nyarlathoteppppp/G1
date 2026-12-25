"""Finding 2 with real processes, finding 3 for `arm`, closing the terminal. Own prefix, synthetic sensors of a standing robot."""
import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review/motion_check")
import os, shutil, signal, time
import numpy as np
from stack2 import Stack
P = f"mchkh{os.getpid()}_"
SAVE = "/tmp/claude-0/s/952302915169/scratchpad/review/motion_check/saved_by_hup"; shutil.rmtree(SAVE, ignore_errors=True)
def moving(s, a, b=1e9): return [x for x in s.trace if a <= x[0] < b and x[1] == "active" and max(map(abs, x[2:])) > 1e-3]
def goal(s):
    try: g = s.guidance().goal; return None if g is None else (g.id, np.round(g.position, 1).tolist())
    except Exception as e: return type(e).__name__
s = Stack(P, "--save", SAVE)
try:
    s.until("mapping", {"do": "status"}); time.sleep(4.0)
    print("--- mapping killed, the operator (or a program) repeats `cancel` until it is answered ok")
    print("  arm ->", s.until("control", {"do": "arm"}))
    for k, pause in enumerate((0.02, 0.05, 0.2)):
        s.until("mapping", {"do": "goto", "x": 12.0, "y": 0.0}); time.sleep(1.5)
        pid = s.children()["mapping"]; os.kill(pid, signal.SIGKILL); t0 = s.now(); tries = 0
        while True:
            tries += 1
            try:
                if s.ask("mapping", {"do": "cancel"}, 0.5).get("ok"): break
            except (OSError, TimeoutError): pass
            time.sleep(pause)
        t1 = s.now(); time.sleep(3.0)
        m = moving(s, t1 + 0.3)
        print(f"  retry every {pause} s: `cancel` answered ok {t1 - t0:.2f} s after the kill (try {tries}); goal 3 s later {goal(s)}; movements later than 0.3 s after the answer: {len(m)}", flush=True)
        s.until("mapping", {"do": "cancel"}); time.sleep(0.5); s.until("control", {"do": "arm"})
        time.sleep(1.0 + 2 * k)                      # the restart delay doubles
    print("--- `arm` sent while the control process is suspended")
    s.until("control", {"do": "disarm"}); time.sleep(1.0); print("  state", s.trace[-1][1])
    c = s.children()["control"]; os.kill(c, signal.SIGSTOP); time.sleep(0.2); t0 = s.now()
    try: print("  arm ->", s.ask("control", {"do": "arm"}))
    except (OSError, TimeoutError) as e: print(f"  arm -> {type(e).__name__}: {e} (after {s.now() - t0:.1f} s)")
    os.kill(c, signal.SIGCONT); t1 = s.now(); time.sleep(4.0)
    print("  after it goes on: states", [(round(t - t1, 2), st) for t, st, _ in [(x[0], x[1], None) for x in s.changes(t1)]][:6], "goal", goal(s))
    s.until("mapping", {"do": "goto", "x": 12.0, "y": 0.0}); t2 = s.now(); time.sleep(2.0)
    m = moving(s, t2); print(f"  goto without another arm: {len(m)} movements" + (f", the first {m[0][0] - t2:.2f} s later" if m else ""))
    print("--- terminal closed (SIGHUP to the process group), started with --save")
    kids = s.children(); t3 = s.now(); os.killpg(s.process.pid, signal.SIGHUP); s.process.wait(20); time.sleep(1.0)
    m = moving(s, t3); print(f"  exit code {s.process.returncode}, parent ended after {s.now() - t3 - 1.0:.2f} s, movements after it {len(m)}, map saved: {os.path.exists(SAVE)}")
finally:
    s.close(); shutil.rmtree(SAVE, ignore_errors=True)
