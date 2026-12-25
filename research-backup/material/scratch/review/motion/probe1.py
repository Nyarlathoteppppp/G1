import sys, time
sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review/motion")
from stack import Stack
s = Stack("review_motion_p_")
try:
    print(s.until("mapping", {"do": "goto", "x": 5.0, "y": 0.5}), round(s.now(), 2))
    print(s.until("control", {"do": "arm"}), round(s.now(), 2))
    for _ in range(24):
        time.sleep(0.7)
        a = s.ask("control", {"do": "status"})
        print(round(s.now(), 2), a["safety"], a["reasons"], a["mode"], a["adapter"], s.trace[-1][2:], a["lost"], a["drift_sigma"])
    print(a["events"])
    print(s.changes())
finally:
    s.close()
for l in s.out: print("   ", l)
