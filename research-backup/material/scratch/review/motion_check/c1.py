"""Finding 1: `cancel` while a search waits for the vector of its phrase, and an odometry restart meanwhile."""
import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review/motion_check")
from common import *
from dataclasses import replace

class Silent:                          # a detector that is still loading, or needs seconds for one picture
    busy = True
    def submit(self, *a): return False
    def poll(self): return None

ps, front = packets(9.0)
print("packets", len(ps), "load", os.getloadavg()[0])

def watch(m, seconds, step=0.25):
    out, last, t0 = [], None, time.monotonic()
    while time.monotonic() - t0 < seconds:
        s, g = m.map.search, m.map.planner
        k = (None if s is None else s.state.value, None if g.goal is None else (g.goal.id, g.goal.kind if hasattr(g.goal, "kind") else "explore" if g.goal.position is None else "goto"), g.path is not None)
        if k != last: out.append((round(time.monotonic() - t0, 2), *k)); last = k
        time.sleep(0.05)
    return out

def case(name, action):
    m = Mapping(g1.core_config(), prefix=P, detector=Silent()); odom = Odom(); time.sleep(0.6)
    r = Runner(m); time.sleep(0.6)
    stop = threading.Event()
    later = [replace(p, session=2.0) for p in ps]
    state = {"packets": ps}
    def pump():
        k = 0
        while not stop.is_set():
            odom.write(state["packets"][k % len(ps)] if k < len(ps) else state["packets"][-1]); k += 1; time.sleep(0.1)
    t = threading.Thread(target=pump, daemon=True); t.start()
    time.sleep(2.5)
    print("---", name)
    print("  find   ->", say("mapping", {"do": "find", "phrase": "fire extinguisher"}))
    time.sleep(1.0)
    print("  search ->", m.map.search.state.value, "goal", m.map.planner.goal)
    action(state, later)
    print("  after  ->", watch(m, 8.0))
    slot = contract.slot(contract.GUIDANCE, prefix=P); g = Guidance.read(slot.read(only_new=False)[1]); slot.close()
    print("  published guidance: goal", None if g.goal is None else (g.goal.id, g.goal.position, g.goal.label), "route points", None if g.path is None else len(g.path), "session", g.session)
    if name.startswith("cancel"):
        front.guidance = replace(g, t=ps[-1].t, session=ps[-1].session)
        out = front.plan(ps[-1].t + 0.05)
        print("  control half with this guidance: mode", out.mode.value, "command", np.round(out.command, 2).tolist())
        print("  second cancel ->", say("mapping", {"do": "cancel"})); time.sleep(0.5); print("  state", m.map.search.state.value, "goal", m.map.planner.goal)
    stop.set(); t.join(); r.end(); print("  error", r.error); m.close(); odom.close()

case("cancel during ASKING", lambda s, l: print("  cancel ->", say("mapping", {"do": "cancel"})))
def restart(s, l): s["packets"] = l; print("  odometry restarted (new session)")
case("odometry restart during ASKING", restart)
clean()
