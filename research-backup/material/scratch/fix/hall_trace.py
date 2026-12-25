"""A robot walks 2 m into a closed hallway and is then asked for a thing that stands behind it. Full lock-step simulation.

    bash wt_run.sh /home/user/wt/r_nav hall_search2.py WIDTH [SEED]

The hallway is 8 m long, the LiDAR has seen all of it, the camera only the half in front of the robot."""
import json, os, sys
import numpy as np
from realtime.navigation.navigator import Mode
from realtime.semantic_memory.depth import ViewConfig
from realtime.simulation.closed_loop import ClosedLoop, RunConfig
from realtime.simulation.detector import DetectorConfig, SimDetector
from realtime.simulation.world import World

width, seed = float(sys.argv[1]), int(sys.argv[2]) if len(sys.argv) > 2 else 0
half = width / 2 + 0.06                       # the walls are 0.12 m thick
w = World(name=f"hall {width}", start=(-1.0, 0.0, 0.0), goal=None, target="extinguisher")
w.floor(-4.2, -half - 0.1, 4.2, half + 0.1)
w.wall(-4, -half, 4, -half).wall(-4, half, 4, half).wall(-4, -half, -4, half).wall(4, -half, 4, half)
w.cylinder(-2.6, half - 0.06 - 0.10, 0.25, 0.09, 0.55, color_a=(0.85, 0.06, 0.05), color_b=(0.80, 0.05, 0.05), checker=0, noise=0.03, label="extinguisher")


class Run(ClosedLoop):
    asked = None

    def _map_aligned(self):
        self.core.nav.go_to(self.to_map((1.0, 0.0)))

    def _background(self):
        if self.asked is None and self.core.nav.mode is Mode.ARRIVED:
            self.asked, self.pose_then = self.robot.t, self.robot.pose()
            self.core.map.find("extinguisher", self.robot.t)
        super()._background()
        n = self.core.front.last_nav if hasattr(self.core, "front") else None
        if n is not None and self.asked is not None:
            key = (n.mode.value, n.note, self.core.front.last_safety.state.value if self.core.front.last_safety else "")
            if key != getattr(self, "_key", None):
                self._key = key
                g = self.core.front.nav.goal
                print(f"   nav {self.robot.t - self.asked:6.1f} {key} at {np.round(self.robot.pose(), 2).tolist()} goal {None if g is None or g.position is None else (np.round(g.position, 2).tolist(), g.yaw and round(g.yaw, 2))} v {np.round(n.command, 2).tolist()}")


sim = Run(w, RunConfig(seed, float(sys.argv[3]) if len(sys.argv) > 3 else 100.0, camera="forward", camera_size=(320, 240), find="extinguisher"), detector=SimDetector(DetectorConfig(), seed, ViewConfig(patch=16)))
r = sim.run()
s, tr = r["search"], np.array(sim.trace)
yaw = np.unwrap(tr[tr[:, 0] > sim.asked, 3])
print(json.dumps({"width": width, "switches": [k for k in os.environ if k.startswith("NO_") and k.endswith("_RULE")], "success": r["success"], "state": s["state"], "asked_at_s": round(sim.asked, 1), "ended_at_s": r["time_s"],
                  "surfaces_seen": round(sim.search.looked_at, 2), "robot_when_asked": np.round(sim.pose_then, 2).tolist(), "robot_at_the_end": np.round(sim.robot.pose(), 2).tolist(),
                  "largest_turn_deg": round(float(np.degrees(np.abs(yaw - yaw[0]).max()))), "collisions": r["collisions"]}))
for t, text in s["log"]:
    print(f"  {t:6.1f}  {text}")
from realtime.semantic_memory.coverage import surfaces
q = sim.search
state, esdf, origin = q._snapshot()
rest = np.array([sim.to_world(p) for p in surfaces(state, origin, sim.core.grid.cell, q.map.things.looked.mask(state.shape, origin, -np.inf))]).reshape(-1, 2)
print(f"  mapped surface that has never been in a picture: {len(rest) * sim.core.grid.cell:.1f} m between x = {rest[:, 0].min():.1f} and {rest[:, 0].max():.1f}; largest distance to a wall on free ground {esdf[state == 1].max():.2f} m" if len(rest) else "  everything has been in a picture")
