"""P2: a running stack that is not armed. A second program creates the sensor channels again (like `live_robot` does) and plays the operator."""
import sys, time
sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review/motion")
import stack
from stack import Stack, Sensors
from realtime.simulation.world import World
s = Stack("review_motion_p2_")
try:
    s.until("mapping", {"do": "status"}); time.sleep(5.0)
    print(f"{s.now():5.1f} s own robot stands, not armed:", s.ask("control", {"do": "status"})["safety"], s.changes()[-1], flush=True)
    def other():                             # another place than that of the first source
        w = World(name="other"); w.floor(-3, -5, 9, 3).wall(-3, -5, 9, -5).wall(-3, 3, 9, 3).wall(-3, -5, -3, 3).wall(9, -5, 9, 3)
        return w.box(3, 1, 0, 4, 2, 1.2).cylinder(6, -3, 0, 0.4, 1.6).box(-2, -4, 0, -1, -3, 0.9)
    stack.room = other
    b = Sensors("review_motion_p2_", seed=5); t = s.now()
    print(f"{t:5.1f} s a second program writes the sensor channels", flush=True)
    while s.now() < t + 25:                  # what LiveRobot._operate does
        try:
            if s.ask("mapping", {"do": "goto", "x": 4.0, "y": 0.0}).get("ok") and s.ask("control", {"do": "arm"}).get("ok"): break
        except (OSError, TimeoutError): pass
        time.sleep(0.3)
    print(f"{s.now():5.1f} s goto and arm accepted"); time.sleep(3.0)
    c = s.ask("control", {"do": "status"})
    print(f"{s.now():5.1f} s control:", c["safety"], c["mode"], "command", [float(v) for v in s.trace[-1][2:]], "events", c["events"][-5:])
    b.close()
finally: s.close()
