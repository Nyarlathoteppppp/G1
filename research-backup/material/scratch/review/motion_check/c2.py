"""Finding 2: requests answered before the first packet of a restarted mapping process. Finding 3: late execution after a timeout.
Finding 6: what is left behind after an exception."""
import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review/motion_check")
from common import *
ps, _ = packets(8.0)
print("packets", len(ps), "load", os.getloadavg()[0])

def goal(m):
    g = m.map.planner.goal
    return None if g is None else (g.id, None if g.position is None else np.round(g.position, 2).tolist())

def start(): return Mapping(g1.core_config(), prefix=P)

def die(m):                 # what kill -9 leaves: the slot in /dev/shm and a socket file that nobody serves
    m.inbox._socket.close()

def second_life(request, after_first_packet=False):
    """first process with a goal at (5, 0), killed; its successor gets `request` before (or after) its first packet"""
    odom = Odom(); m = start()
    for p in ps[:20]: odom.write(p); m._next_background = 0; m.step()
    m.map.planner.go_to([5.0, 0.0]); m._next_background = 0; m.step()
    odom.write(ps[20]); m._next_background = 0; m.step()
    before = goal(m); die(m)
    n = start(); left = n._left
    r = Runner(n)
    if after_first_packet:
        odom.write(ps[21]); time.sleep(0.3)
    answer = say("mapping", request); between = goal(n)
    time.sleep(0.05)
    for p in ps[21 + after_first_packet:27]: odom.write(p); time.sleep(0.1)
    time.sleep(0.4)
    s = contract.slot(contract.GUIDANCE, prefix=P); g = Guidance.read(s.read(only_new=False)[1]); s.close()
    print(f"  before {before}, left behind {None if left is None else left.goal.id}, {request} -> {answer}, goal then {between}, one second later {goal(n)}, published {None if g.goal is None else (g.goal.id, np.round(g.goal.position,2).tolist())}, resumed {n.lat.events('resumed')}")
    r.end(); n.close(); odom.close()

print("--- finding 2")
second_life({"do": "cancel"})
second_life({"do": "cancel"}, after_first_packet=True)
second_life({"do": "goto", "x": 1.5, "y": 0.5})

print("--- finding 3")
odom = Odom(); m = start()
for p in ps[:20]: odom.write(p); m._next_background = 0; m.step()
real = m.map.save
m.map.save = lambda path: time.sleep(4.0)          # a map that takes 4 s to write (1 M voxels need as long)
r = Runner(m); out = {}
t = threading.Thread(target=lambda: out.update(save=say("mapping", {"do": "save", "path": "/nonexistent"}, 60.0))); t.start(); time.sleep(0.3)
t0 = time.monotonic(); a = say("mapping", {"do": "goto", "x": 3.0, "y": 0.5}); t1 = time.monotonic()
print(f"  goto during the save -> {a!r} after {t1 - t0:.2f} s, goal {goal(m)}")
a = say("mapping", {"do": "cancel"}, 0.2); print("  cancel, client gives up ->", repr(a))
t.join(); time.sleep(0.3); print("  after the save: goal", goal(m), out, "goals given so far", m.map.planner._count if hasattr(m.map.planner, "_count") else "?")
r.end(); m.map.save = real

print("--- finding 3b: only the goto was sent, nothing cancels it")
m.map.save = lambda path: time.sleep(4.0)
r = Runner(m); t = threading.Thread(target=lambda: say("mapping", {"do": "save", "path": "/nonexistent"}, 60.0)); t.start(); time.sleep(0.3)
a = say("mapping", {"do": "goto", "x": 3.0, "y": 0.5}); print("  goto ->", repr(a), "goal", goal(m)); t.join(); odom.write(ps[20]); time.sleep(0.5)
print("  after the save: goal", goal(m), "route", m.map.planner.path is not None)
r.end(); m.map.save = real; m.close(); odom.close()

print("--- finding 6")
for how in ("kill -9", "exception, then close() as in app.mapping"):
    odom = Odom(); m = start()
    for p in ps[:20]: odom.write(p); m._next_background = 0; m.step()
    m.map.planner.go_to([5.0, 0.0]); m._next_background = 0; m.step(); frame = m.map.frame
    die(m) if how == "kill -9" else m.close()
    n = start(); print(f"  {how}: left behind {None if n._left is None else ('goal', n._left.goal.id, 'same frame', n._left.frame == frame)}")
    for p in ps[20:24]: odom.write(p); n._next_background = 0; n.step()
    print(f"    goal {goal(n)}, frame kept {n.map.frame == frame}"); n.close(); odom.close()
clean()
