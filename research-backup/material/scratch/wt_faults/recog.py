"""Why is the robot not recognised after the restart of its odometry? argv: scene, seed of `poses`, kind, duration, end of the simulation"""
import sys, numpy as np
from realtime.benchmarks.fault_matrix import BEGIN, REACTION, poses
from realtime.simulation.closed_loop import ClosedLoop, Fault, RunConfig
from realtime.simulation.world import SCENES
from realtime.runtime import stored
from realtime.mapping import backend, consistency

scene, seed, kind, duration, end = sys.argv[1], int(sys.argv[2]), sys.argv[3], float(sys.argv[4]), float(sys.argv[5])
start = poses(scene, seed + 1)[seed]
print("start", start)
world = SCENES[scene]()
world.start = start
sim = ClosedLoop(world, RunConfig(seed, end, faults=[Fault(kind, BEGIN, BEGIN + duration)]))
sim.at(BEGIN + duration + REACTION, setattr, sim.run_cfg, "rearm", True)
old = backend.MapBackend.relocalize
check = consistency.ConsistencyCheck.__call__
notes = []
def c(self, T, cloud, ground):
    k = check(self, T, cloud, ground)
    if np.linalg.norm(T[:2, 3] - (np.linalg.inv(sim.T_true_odom) @ sim._true_pose(sim.robot.t - 0.1))[:2, 3]) < 0.3:
        c0 = self.cfg; pp = (cloud @ T[:3, :3].T + T[:3, 3]); h = pp[:, 2] - ground; up = pp[(h > c0.low) & (h < c0.high)]
        seen = self._count(up[:, :2]) >= 2
        jj, ii = np.nonzero(seen & (self.state == consistency.FREE) & (self.esdf > c0.clear))
        notes.append("NEW cells " + " ".join(f"{x:.1f},{y:.1f}" for x, y in sorted({(round(float(self.origin[0] + (i + .5) * self.cell), 1), round(float(self.origin[1] + (j + .5) * self.cell), 1)) for i, j in zip(ii, jj)})))
    notes.append(f"({T[0,3]:.2f},{T[1,3]:.2f},{np.degrees(np.arctan2(T[1,0],T[0,0])):.0f}: common {k.common:.1f} new {k.new:.2f} missing {k.missing:.2f} limit {k.limit:.2f})")
    return k
def r(self, cloud, T, ids=None, check=None):
    notes.clear()
    x = old(self, cloud, T, ids, check)
    true = np.linalg.inv(sim.T_true_odom) @ sim._true_pose(sim.robot.t - 0.1)
    print(f"{sim.robot.t:6.1f}  true ({true[0,3]:.2f},{true[1,3]:.2f},{np.degrees(np.arctan2(true[1,0],true[0,0])):.0f}) people {[tuple(np.round((np.linalg.inv(sim.T_true_odom) @ np.array([*w.position()[:2], 0, 1]))[:2], 1).tolist()) for w in sim.world.walkers]}\n        ok {x.ok} inlier {x.inlier_ratio:.3f} runner-up {x.runner_up:.3f} refused {x.refused} at ({x.T_map_imu[0,3]:.2f},{x.T_map_imu[1,3]:.2f}) cloud {len(cloud)} keyframes {len(self.keyframes)}", " ".join(notes), flush=True)
    return x
backend.MapBackend.relocalize = r
consistency.ConsistencyCheck.__call__ = c
rep = sim.run()
print({k: rep[k] for k in ("success", "time_s", "goal_distance_m") if k in rep}, sim.core.map.joined)
