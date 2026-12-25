"""Finding 5: what the successor of a mapping process finds, after SIGKILL and after an uncaught Python error (the `finally` of app.mapping)."""
import sys, os, shutil, time, subprocess, types, traceback
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import *
from pathlib import Path
from realtime.runtime import contract
from realtime.runtime.messages import Report
from realtime.runtime.processes import Mapping
r2, truth2 = cached("room_r2", None)
work = Path(HERE) / "x5"; shutil.rmtree(work, ignore_errors=True); work.mkdir(); os.chdir(work)
cfg = g1.core_config(); PRE = f"rvchk{os.getpid()}_"; SLOT = Path("/dev/shm") / (PRE + contract.GUIDANCE)
ring, report = contract.ring(contract.ODOM, True, PRE), contract.slot(contract.REPORT, True, prefix=PRE)
report.write(Report(0.0).buffer())
def ask(m, **q):
    out = []; keep = m.inbox.reply; m.inbox.reply = lambda _, a: out.append(a); m._request(q); m.inbox.reply = keep; return out[0]
def push(m, ps):
    for p in ps:
        ring.write(p.buffer())
        while m.step(): pass
def trial(how, i):
    live = f"live{i}"
    data = shifted(r2, 20.0 + i, np.eye(4), 100.0 * i)
    m = Mapping(cfg, prefix=PRE, autosave=None); push(m, data[:90])
    ask(m, do="goto", x=6.0, y=0.5); m.map.save(live); m._next_background = 0.0; m.step(); a = m.map.frame
    if how == "exception":
        try:
            try: raise RuntimeError("any uncaught error of the loop")
            finally: m.close()                                   # app.mapping, lines 111-122
        except RuntimeError: pass
    else:                                                        # SIGKILL: nothing is closed, the files stay
        m.inbox.sock.close() if hasattr(m.inbox, "sock") else None
    print(f"{how}: slot left behind: {SLOT.exists()}")
    n = Mapping(cfg, prefix=PRE, stored=live, autosave=live)
    push(n, data[90:92])
    print("   successor: knows the last guidance:", n._left is not None or n.map.frame == a, "| frame", "the same" if n.map.frame == a else "ANOTHER", "| goal", None if n.map.planner.goal is None else n.map.planner.goal.position,
          "| localised", n.map.joined, "| goto ->", ask(n, do="goto", x=6.0, y=0.5))
    first = None
    for q in data[92:]:
        ring.write(q.buffer())
        while n.step(): pass
        n._next_background = 0.0; n.map._next_search = -np.inf
        if n.map.joined and first is None: first = q.t - data[91].t
    print("   recognised again after", first if first is None else round(first, 1), "s of further walking | frame", "the same" if n.map.frame == a else "ANOTHER", "| goal", n.map.planner.goal)
    n.close()
try:
    trial("sigkill", 1)
    trial("exception", 2)
    print("== a slot that the version before this change has left behind")
    src = subprocess.run(["git", "-C", "/home/user/wt/review", "show", "2cc65d7:realtime/runtime/messages.py"], capture_output=True, text=True, check=True).stdout
    old = types.ModuleType("realtime.runtime.messages_old"); old.__package__ = "realtime.runtime"; sys.modules[old.__name__] = old
    exec(compile(src, "messages_old.py", "exec"), old.__dict__)
    s = contract.slot(contract.GUIDANCE, True, prefix=PRE); s.write(old.Guidance(1.0, np.eye(4)).buffer())     # not closed: killed
    for i in (1, 2):
        try: Mapping(cfg, prefix=PRE); print("   start", i, "works")
        except Exception as e: print("   start", i, f"-> {type(e).__name__}: {e}; slot still there: {SLOT.exists()}")
finally:
    ring.close(); report.close()
    for f in Path("/dev/shm").glob(PRE + "*"): f.unlink()
