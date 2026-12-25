"""D: SIGTERM to the parent process only, while the armed robot walks along a route."""
import os, shutil, signal, sys, time
sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review/motion")
from stack import Stack
args = sys.argv[1:]
s = Stack("review_motion_d_", *args)
try:
    s.until("mapping", {"do": "goto", "x": 5.0, "y": 0.5}); 
    s.until("control", {"do": "arm"})
    time.sleep(4.0)
    print("children", s.children(), "last command", s.trace[-1])
    t = s.now(); os.kill(s.process.pid, signal.SIGTERM)
    s.process.wait(40); end = s.now()
    time.sleep(0.2)
    moving = [q for q in s.trace if q[0] > t and q[1] == "active" and abs(q[2]) + abs(q[3]) + abs(q[4]) > 0.01]
    print(f"SIGTERM at {t:.2f}; parent ended after {end - t:.2f} s; last active non-zero command {moving[-1][0] - t:.2f} s after the signal: {moving[-1]}" if moving else "no motion after the signal")
    print("path commanded after the signal [m]:", round(sum(q[2] * 0.02 for q in moving), 2), "commands", len(moving))
    print("changes since the signal", s.changes(t))
finally:
    s.close()
for l in s.out: print("   ", l)
