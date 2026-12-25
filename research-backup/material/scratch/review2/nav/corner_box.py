"""The robot walks out of a side corridor into a hall that it knows. Since its last visit somebody has put a thing WIDTH wide on the
route, AHEAD m beyond the corner. The robot is walking all the time, it does not start next to the thing. Full lock-step simulation.

    bash wt_run.sh /home/user/wt/r_nav corner_box.py WIDTH AHEAD [SEED]
"""
import json, os, sys
import numpy as np
from realtime.simulation.closed_loop import ClosedLoop, RunConfig
from realtime.simulation.world import World

width, ahead, seed = float(sys.argv[1]), float(sys.argv[2]), int(sys.argv[3]) if len(sys.argv) > 3 else 0
x = ahead                                    # the corner is at the origin
w = World(name="corner", start=(0.0, -6.0, np.pi / 2), goal=(x + 3.0, 0.0, None))
w.floor(-1.2, -7.2, x + 5, 2.6)
w.wall(-1.0, -7.0, 1.0, -7.0).wall(-1.0, -7.0, -1.0, 2.4).wall(1.0, -7.0, 1.0, -2.4).wall(1.0, -2.4, x + 4.8, -2.4).wall(-1.0, 2.4, x + 4.8, 2.4).wall(x + 4.8, -2.4, x + 4.8, 2.4)
w.box(-0.9, -6.9, 0, -0.5, -6.4, 0.9, label="bin").box(x + 3.6, -2.2, 0, x + 4.6, -1.6, 1.2, label="crate").box(2.0, 1.9, 0, 3.0, 2.3, 1.5, label="shelf")
new = len(w.items)
w.box(x, -width / 2, -30.0, x + 0.5, width / 2, -28.8, label="cart", solid=False)       # still out of sight


class Run(ClosedLoop):
    leg, notes, placed_at, again_at = 0, None, None, None

    def _map_aligned(self):
        self.leg += 1
        if self.leg == 3:                    # the last order
            self.again_at = self.robot.t
        super()._map_aligned()

    def _lidar(self):
        if self.leg == 2 and self.placed_at is None and self.core.nav.mode.value == "arrived":
            self.placed_at = self.robot.t
            self.scene.move(new, np.array([x + 0.25, 0.0, 0.6], np.float32))
        super()._lidar()

    def _plan(self):
        super()._plan()
        n = self.core.last_nav
        self.notes = self.notes or []
        if self.leg == 3 and n is not None and (not self.notes or self.notes[-1][1:3] != (n.mode.value, n.note)):
            self.notes.append((round(self.robot.t - self.again_at, 1), n.mode.value, n.note, np.round(self.robot.pose(), 1).tolist()))


sim = Run(w, RunConfig(seed, 160.0, tour=((0.0, -6.0), (x + 3.0, 0.0))))
r = sim.run()
print(json.dumps({"width": width, "ahead": ahead, "seed": seed, "switches": [k for k in os.environ if k.startswith("NO_") and k.endswith("_RULE")], "legs": sim.leg, "placed_at": sim.placed_at and round(sim.placed_at, 1),
                  "asked_again_at": sim.again_at and round(sim.again_at, 1), "mode": r["mode"], "ended_at": r["time_s"], "end": np.round(sim.robot.pose(), 2).tolist(), "goal_distance_m": r["goal_distance_m"], "safety": r["safety"]}))
for n in (sim.notes or [])[:40]:
    print("  ", *n)
if "-v" in sys.argv:
    tr = np.array(sim.trace)
    for row in tr[tr[:, 0] > sim.again_at][::10]:
        print("     ", np.round(row[:10], 2).tolist())
