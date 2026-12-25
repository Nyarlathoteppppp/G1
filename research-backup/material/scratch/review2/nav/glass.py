"""Something that the LiDAR does not see stands in the way (a glass pane): the robot walks against it. Full lock-step simulation.

    bash wt_run.sh /home/user/wt/r_nav glass.py [SEED] [SECONDS] [HEIGHT] [GOAL_X]        HEIGHT of the pane above the floor, it stands at x = 3 [m]
How long does it push, and does it ever give up? The pane is a contact in the physics and is missing in the ray-caster."""
import json, os, sys
import numpy as np
from realtime.simulation.closed_loop import ClosedLoop, Fault, RunConfig
from realtime.simulation.world import World

seed = int(sys.argv[1]) if len(sys.argv) > 1 else 0
seconds = float(sys.argv[2]) if len(sys.argv) > 2 else 90.0
height = float(sys.argv[3]) if len(sys.argv) > 3 else 2.0
goal_x = float(sys.argv[4]) if len(sys.argv) > 4 else 6.0


class Glassy(World):
    def scene(self):
        s, ids = super().scene()
        for i, o in enumerate(self.items):
            if o.label == "glass":
                s.set_active(i, False)
        return s, ids


w = Glassy(name="glass", start=(0.0, 0.0, 0.0), goal=(goal_x, 0.0, None))
w.floor(-2, -2.5, 9, 2.5).wall(-2, -2.5, 9, -2.5).wall(-2, 2.5, 9, 2.5).wall(-2, -2.5, -2, 2.5).wall(9, -2.5, 9, 2.5)
w.box(1.0, 1.7, 0, 2.0, 2.4, 0.8, label="table").cylinder(6.5, -1.9, 0, 0.3, 1.5)
w.box(3.0, -2.4, 0, 3.02, 2.4, height, label="glass")
rows = []


class Run(ClosedLoop):
    def _plan(self):
        super()._plan()
        n, nav = self.core.last_nav, self.core.front.nav
        if n is not None:
            rows.append((self.robot.t, n.mode.value, n.note, nav._recoveries, self.core.safety.state.value, float(self.robot.pose()[0]), self.core.front.free if hasattr(self.core.front, "free") else None))


every = float(os.environ.get("HICCUP", 0))      # the scans stop for 0.5 s every so many seconds, as on a machine that is too slow now and then
faults = [Fault("lidar_loss", t, 0.5) for t in np.arange(8.0, seconds, every)] if every else []
sim = Run(w, RunConfig(seed, seconds, faults=faults))
r = sim.run()
gate = [(g[0], g[1], tuple(g[2])) for g in sim.gate]
states, last = [], None
for t, s, why in gate:
    if (s, why) != last:
        states.append((round(t, 2), s, *why)); last = (s, why)
at = [x for x in rows if x[5] > 2.3]
t_contact = at[0][0] if at else None
holds = [s for s in states if s[1] == "hold"]
pushing = sum(0.02 for g in sim.gate if t_contact and g[0] > t_contact and g[3] > 0.1)
print(json.dumps({"seed": seed, "height": height, "hiccup_every_s": every, "switches": [k for k in os.environ if k.startswith("NO_") and k.endswith("_RULE")], "mode": r["mode"], "time_s": r["time_s"], "at_the_pane_since_s": t_contact and round(t_contact, 1),
                  "end": np.round(sim.robot.pose(), 2).tolist(), "holds": len(holds), "reasons": sorted({x for s in holds for x in s[2:]}), "recoveries": max(x[3] for x in rows), "commanded_forward_s": round(pushing, 1),
                  "safety": r["safety"], "falls": r.get("falls")}))
last = None
for x in rows:
    k = x[1:5]
    if k != last and t_contact and x[0] > t_contact - 1:
        print("  ", round(x[0], 1), *k, round(x[5], 2)); last = k
