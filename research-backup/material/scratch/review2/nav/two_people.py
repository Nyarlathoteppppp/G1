"""Like new_box.py, but instead of a cart two people come and stand on the route, WIDTH apart from shoulder to shoulder, and talk.

A hall 6.4 m wide, all of it known. While the robot is at the other end somebody puts a thing WIDTH wide on the route. Then the robot
stands DISTANCE away from it and gets a goal behind it. There are more than 2 m of known free floor on both sides of the thing.
Full lock-step simulation.

    bash wt_run.sh /home/user/wt/r_nav two_people.py WIDTH DISTANCE [SEED]
"""
import json, os, sys
import numpy as np
from realtime.simulation.closed_loop import ClosedLoop, RunConfig
from realtime.simulation.world import Walker, World

width, distance, seed = float(sys.argv[1]), float(sys.argv[2]), int(sys.argv[3]) if len(sys.argv) > 3 else 0
home = (8.0 - distance, 0.0)
w = World(name="hall", start=(*home, 0.0), goal=(11.0, 0.0, None))
w.floor(-6, -3.2, 13, 3.2)
w.wall(-6, -3.2, 13, -3.2).wall(-6, 3.2, 13, 3.2).wall(-6, -3.2, -6, 3.2).wall(13, -3.2, 13, 3.2)
w.box(1.0, 2.3, 0, 2.2, 3.0, 0.8, label="table").box(11.4, -2.9, 0, 12.2, -2.1, 1.2, label="crate").cylinder(5.0, -2.7, 0, 0.25, 1.4, label="pot").box(7.0, 2.5, 0, 8.0, 3.1, 1.5, label="shelf")
for side in (-1, 1):                          # they come while the robot is at the other end, and stay
    w.walkers.append(Walker([(8.25, side * 2.2), (8.25, side * (width / 2 - 0.22))], speed=0.8, start=62.0))


class Run(ClosedLoop):
    leg, notes, placed_at, again_at = 0, None, None, None

    def _map_aligned(self):
        self.leg += 1
        if self.leg == 4:                    # the last order
            self.again_at = self.robot.t
        super()._map_aligned()

    def _lidar(self):
        if self.leg == 2 and self.placed_at is None and self.core.nav.mode.value == "arrived":
            self.placed_at = self.robot.t
        super()._lidar()

    def _plan(self):
        super()._plan()
        n = self.core.last_nav
        self.notes = self.notes or []
        if self.leg == 4 and n is not None and (not self.notes or self.notes[-1][1:3] != (n.mode.value, n.note)):
            self.notes.append((round(self.robot.t - self.again_at, 1), n.mode.value, n.note, np.round(self.robot.pose(), 1).tolist()))


sim = Run(w, RunConfig(seed, 200.0, tour=((-4.0, 0.0), home, (11.0, 0.0))))
r = sim.run()
print(json.dumps({"width": width, "distance": distance, "seed": seed, "switches": [k for k in os.environ if k.startswith("NO_") and k.endswith("_RULE")], "legs": sim.leg, "placed_at": sim.placed_at and round(sim.placed_at, 1),
                  "asked_again_at": sim.again_at and round(sim.again_at, 1), "mode": r["mode"], "ended_at": r["time_s"], "end": np.round(sim.robot.pose(), 2).tolist(), "goal_distance_m": r["goal_distance_m"], "safety": r["safety"]}))
for n in (sim.notes or [])[:40]:
    print("  ", *n)
