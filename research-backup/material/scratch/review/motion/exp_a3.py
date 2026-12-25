"""A3: full stack, armed, on the way to a goal. The mapping process is killed; `cancel` is repeated until it is accepted. Does the robot stop?"""
import os, signal, sys, time
sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review/motion")
from stack import Stack
s = Stack("review_motion_a3_", "--viewer", "--port", "18932")
try:
    print("goto  ", s.until("mapping", {"do": "goto", "x": 5.0, "y": 0.5})); print("arm   ", s.until("control", {"do": "arm"})); time.sleep(2.0)
    for trial in range(3):
        pid = s.children()["mapping"]; os.kill(pid, signal.SIGKILL); k = s.now(); time.sleep(0.2)
        a = s.until("mapping", {"do": "cancel"}, period=0.02); t = s.now(); time.sleep(4.0)
        g = s.guidance()
        moving = [q for q in s.trace if q[0] > t + 0.3 and q[1] == "active" and abs(q[2]) > 0.05]
        print(f"mapping killed, cancel accepted after {t - k:.2f} s: {a}; 4 s later: goal {None if g.goal is None else g.goal.position[:2].tolist()}, "
              f"non-zero active commands since the answer: {len(moving)}, last {moving[-1][0] - t if moving else float('nan'):.2f} s after it, e.g. {[float(v) for v in moving[-1][2:]] if moving else None}", flush=True)
        print("     changes since the kill:", s.changes(k)[:8], flush=True)
        if g.goal is None: s.until("mapping", {"do": "goto", "x": 5.0, "y": 0.5}); time.sleep(1.0)
finally: s.close()
