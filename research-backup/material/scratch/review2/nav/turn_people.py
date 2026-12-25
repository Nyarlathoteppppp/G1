"""A goal in a doorway with a heading for which there is no room: the planner believes that the hands fit, the safety gate stops the turn.
Somebody walks to and fro two metres away and is never in the way. Does the robot notice that it does not get on? Full lock-step simulation.

    bash wt_run.sh /home/user/wt/r_nav turn_people.py DOOR PEOPLE [SEED] [SECONDS]     DOOR: width [m], PEOPLE: 0 | 1
"""
import json, os, sys
import numpy as np
from realtime.simulation.closed_loop import ClosedLoop, RunConfig
from realtime.simulation.world import Walker, World

gap, people, seed = float(sys.argv[1]), int(sys.argv[2]), int(sys.argv[3]) if len(sys.argv) > 3 else 0
seconds = float(sys.argv[4]) if len(sys.argv) > 4 else 120.0
w = World(name="door", start=(0.0, 0.0, 0.0), goal=(3.27, 0.0, None))
w.floor(-2, -2.6, 7, 2.6)
w.wall(-2, -2.5, 7, -2.5).wall(-2, 2.5, 7, 2.5).wall(-2, -2.5, -2, 2.5).wall(7, -2.5, 7, 2.5)
w.wall(3, -2.5, 3, -gap / 2 - 0.06).wall(3, gap / 2 + 0.06, 3, 2.5)
w.box(-1.8, 1.4, 0, -1.0, 2.3, 1.6, label="shelf").box(5.8, -2.4, 0, 6.8, -1.8, 0.8, label="table")
if people:
    w.walkers.append(Walker([(4.9, -1.2), (4.9, 1.2)], speed=0.9, loop=True))
heading = 1.4 if "--heading" not in sys.argv else float(sys.argv[sys.argv.index("--heading") + 1])
notes, gate = [], []


class Run(ClosedLoop):
    def _map_aligned(self):
        self.core.nav.go_to(self.to_map((3.27, 0.0)), heading)

    def _plan(self):
        super()._plan()
        n, nav, s = self.core.last_nav, self.core.front.nav, self.core.safety
        if n is not None:
            key = (n.mode.value, n.note, nav._recoveries)
            if not notes or notes[-1][1:4] != key:
                notes.append((round(self.robot.t, 1), *key, np.round(self.robot.pose(), 2).tolist()))
            if n.note == "final turn":
                gate.append((self.robot.t, tuple(self.core.front.last_safety.reasons), float(n.command[2]), float(self.core.front.last_safety.command[2])))


sim = Run(w, RunConfig(seed, seconds))
r = sim.run()
blocked = sum("turn_blocked" in g[1] for g in gate) * 0.1
print(json.dumps({"door": gap, "people": people, "seed": seed, "switches": [k for k in os.environ if k.startswith("NO_") and k.endswith("_RULE")], "mode": r["mode"], "ended_at": r["time_s"], "end": np.round(sim.robot.pose(), 2).tolist(),
                  "in_the_last_turn_s": round(len(gate) * 0.1, 1), "turn_stopped_by_the_gate_s": round(blocked, 1), "recoveries": notes[-1][3], "collisions": r["collisions"], "min_person_distance": r.get("min_person_distance")}))
for n in notes[:30]:
    print("  ", *n)
