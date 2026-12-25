"""Many goals with a heading in an empty room: does the robot ever 'recover' although nothing is in its way? Full lock-step simulation.
    wt_run.sh WORKTREE turns_open.py SEED SECONDS [max_wz] [max_vx]
"""
import json, os, sys
import numpy as np
from realtime.config import g1
from realtime.runtime.core import RealtimeCore
from realtime.simulation.closed_loop import ClosedLoop, RunConfig
from realtime.simulation.world import World

seed, seconds = int(sys.argv[1]), float(sys.argv[2])
wz = float(sys.argv[3]) if len(sys.argv) > 3 else None
vx = float(sys.argv[4]) if len(sys.argv) > 4 else None
rng = np.random.default_rng(100 + seed)
w = World(name="open", start=(0.0, 0.0, 0.0), goal=(1.0, 0.0, 0.0))
w.floor(-5, -5, 5, 5).wall(-5, -5, 5, -5).wall(-5, 5, 5, 5).wall(-5, -5, -5, 5).wall(5, -5, 5, 5)
w.box(-4.5, 3.2, 0, -3.6, 4.4, 1.0, label="crate").cylinder(4.0, -4.0, 0, 0.3, 1.5)
log = []


class Run(ClosedLoop):
    def _map_aligned(self):
        p, yaw = rng.uniform(-3, 3, 2), rng.uniform(-np.pi, np.pi)
        self.world.goal = (*p, None)
        self.core.nav.go_to(self.to_map(p), yaw)
        log.append({"t": round(self.robot.t, 1), "goal": np.round([*p, yaw], 2).tolist(), "rec": 0, "notes": []})

    def _plan(self):
        super()._plan()
        n, nav = self.core.last_nav, self.core.front.nav
        if log and n is not None:
            log[-1]["rec"], log[-1]["end"] = nav._recoveries, nav.mode.value
            key = [n.mode.value, n.note]
            if not log[-1]["notes"] or log[-1]["notes"][-1][1:] != key:
                log[-1]["notes"].append([round(self.robot.t - log[-1]["t"], 1), *key])


core = RealtimeCore(g1.limit_speed(g1.core_config(), vx, wz) if wz else g1.core_config())
sim = Run(w, RunConfig(seed, seconds, tour=tuple((0, 0) for _ in range(500)), rest=0.3), core)
r = sim.run()
bad = [g for g in log if g["rec"]]
print(json.dumps({"seed": seed, "switches": [k for k in os.environ if k.startswith("NO_") and k.endswith("_RULE")], "max_wz": wz, "max_vx": vx, "goals": len(log), "with_recovery": len(bad), "failed": sum(g.get("end") == "failed" for g in log),
                  "collisions": r["collisions"], "safety": r["safety"]}))
for g in bad:
    print("  ", json.dumps(g))
