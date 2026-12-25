"""The robot walks through a door into the next room and comes back. While it is at the other end of the first room somebody closes
the door. Then it stands DISTANCE away from this door and shall go to the next room again. There is a second door in the same
wall, 2.1 m beside the first one, which is open all the time. Full lock-step simulation.

    bash wt_run.sh /home/user/wt/r_nav closed_door.py DISTANCE [SEED]
"""
import json, os, sys
import numpy as np
from realtime.simulation.closed_loop import ClosedLoop, RunConfig
from realtime.simulation.world import World

distance, seed = float(sys.argv[1]), int(sys.argv[2]) if len(sys.argv) > 2 else 0
home = (8.0 - distance, 0.0)
w = World(name="two doors", start=(*home, 0.0), goal=(10.5, 0.0, None))
w.floor(-6, -3.2, 13, 3.2)
w.wall(-6, -3.2, 13, -3.2).wall(-6, 3.2, 13, 3.2).wall(-6, -3.2, -6, 3.2).wall(13, -3.2, 13, 3.2)
w.wall(8, -3.2, 8, -0.475).wall(8, 0.475, 8, 1.6).wall(8, 2.55, 8, 3.2)              # doors of 0.95 m at y = 0 and y = 2.1
w.box(1.0, 1.9, 0, 2.2, 2.7, 0.8, label="table").box(11.4, -2.6, 0, 12.2, -1.8, 1.2, label="crate").cylinder(5.0, -2.2, 0, 0.25, 1.4, label="pot")
leaf = len(w.items)
w.box(7.97, -0.475, -30.0, 8.03, 0.475, -27.3, label="door leaf", solid=False)       # still out of sight


class Run(ClosedLoop):
    leg, notes, closed_at, again_at = 0, None, None, None

    def _map_aligned(self):
        self.leg += 1
        if self.leg == 4:                    # the last order: again to the other room
            self.again_at = self.robot.t
        super()._map_aligned()

    def _lidar(self):
        if self.leg == 2 and self.closed_at is None and self.core.nav.mode.value == "arrived":
            self.closed_at = self.robot.t
            self.scene.move(leaf, np.array([8.0, 0.0, 1.35], np.float32))
        super()._lidar()

    def _plan(self):
        super()._plan()
        n = self.core.last_nav
        self.notes = self.notes or []
        if self.leg == 4 and n is not None and (not self.notes or self.notes[-1][1:3] != (n.mode.value, n.note)):
            self.notes.append((round(self.robot.t - self.again_at, 1), n.mode.value, n.note, np.round(self.robot.pose(), 1).tolist()))


sim = Run(w, RunConfig(seed, 200.0, tour=((-4.0, 0.0), home, (10.5, 0.0))))
r = sim.run()
print(json.dumps({"start_to_closed_door_m": distance, "seed": seed, "switches": [k for k in os.environ if k.startswith("NO_") and k.endswith("_RULE")], "legs": sim.leg, "door_closed_at": sim.closed_at and round(sim.closed_at, 1),
                  "asked_again_at": sim.again_at and round(sim.again_at, 1), "mode": r["mode"], "ended_at": r["time_s"], "end": np.round(sim.robot.pose(), 2).tolist(), "goal_distance_m": r["goal_distance_m"], "safety": r["safety"]}))
for n in (sim.notes or [])[:40]:
    print("  ", *n)
