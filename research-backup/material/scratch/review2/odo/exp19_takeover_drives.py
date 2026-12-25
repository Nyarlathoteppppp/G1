"""`takeover`: "somebody uses the remote". In the simulation the robot stands meanwhile. Here the person really drives it: 0.5 m/s along the
way with the most room, for the 5 s of the fault. Does the system go on as the matrix says? Simulation."""
import json, sys
import numpy as np
from realtime.benchmarks import fault_matrix as fm
from realtime.simulation import closed_loop as cl

obey = cl.ClosedLoop._obey


def remote(sim):
    x, y, h = (*sim.robot.pose()[:2], sim.robot.pose()[2]) if len(sim.robot.pose()) == 3 else (*sim.robot.pose()[:2], sim.robot.pose()[-1])
    best, cmd = -1.0, np.zeros(3)
    for w in (0.0, 0.4, -0.4, 0.8, -0.8):
        px, py, ph, room = x, y, h, 9.0
        for _ in range(15):
            ph += 0.1 * w; px += 0.05 * np.cos(ph); py += 0.05 * np.sin(ph)
            room = min(room, sim.world.clearance(np.array([px, py, 0.0])))
        if min(room, 0.8) > best + 0.02:
            best, cmd = min(room, 0.8), np.array([0.5, 0.0, w])
    return cmd if best > 0.35 else np.array([0.0, 0.0, 0.7])


def driven(self, command):
    if self.fault("takeover"):
        if getattr(self, "_remote_t", -1.0) + 0.1 < self.robot.t:
            self._remote_t, self._remote = self.robot.t, remote(self)
        command = self._remote
    obey(self, command)


scene, k, duration, mode = sys.argv[1], int(sys.argv[2]), float(sys.argv[3]), sys.argv[4]
if mode == "driven":
    cl.ClosedLoop._obey = driven
case = next(c for c in fm.CASES if c.kind == "takeover" and c.duration == 5.0)
case = fm.Case("takeover", duration, stop=case.stop, reason=case.reason, operator=True)
start = fm.poses(scene, k + 1)[k]
r = fm.one((scene, case, k, start, None))
print(mode, json.dumps({x: r[x] for x in ("result", "time_s", "goal_distance_m", "fallen", "contacts", "walked_m", "reasons", "armed", "armed_later", "active_after", "moving_after",
                                          "recoveries", "odometry_restarts", "recognised", "map_error_cm")}))
for e in r["events"]:
    print("   ", e)
print("   matrix:", fm.violations(r, case) or "as expected")
