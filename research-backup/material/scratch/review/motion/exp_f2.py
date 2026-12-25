"""F2: full stack, armed, on the way to a goal; the operator's command line sends a new goal that is not a number, then one in millimetres."""
import subprocess, sys, time
sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review/motion")
from stack import Stack
s = Stack("review_motion_f2_")
def cli(*a):
    r = subprocess.run([sys.executable, "-m", "realtime.runtime.app", *a, "--prefix", s.p], capture_output=True, text=True, timeout=30)
    return r.returncode, " ".join((r.stdout + r.stderr).split())[-160:]
try:
    s.until("mapping", {"do": "goto", "x": 5.0, "y": 0.5}); print("arm", s.until("control", {"do": "arm"})); time.sleep(1.5)
    for goal in (("nan", "0"), ("inf", "0")):
        t = s.now(); print("app goto", *goal, "->", cli("goto", "--prefix", s.p, *goal) if goal[0] == "--" else cli("goto", *goal), flush=True)
        time.sleep(12.0)
        g = s.guidance(); m = [q for q in s.trace if q[0] > t + 1 and q[1] == "active" and abs(q[2]) > 0.05]
        print("   12 s later: session", round(g.session, 1), "goal", None if g.goal is None else (g.goal.id, g.goal.position[:2].tolist()), "| non-zero active commands", len(m), "|", [f"{x - t:.1f} s {l}" for x, l in s.out if x > t and ("mapping" in l and "[" in l or "Error" in l)][:4], flush=True)
finally: s.close()
