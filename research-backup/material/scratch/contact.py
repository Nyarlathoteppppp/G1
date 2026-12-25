"""Records every plan of one run, with the true pedestrians: contact.py USAGE DELAY SEED OUT"""
import sys, json, numpy as np
from realtime.benchmarks.closed_loop_batch import start_poses
from realtime.benchmarks import model_delay as md
from realtime.simulation.world import SCENES
from realtime.simulation.closed_loop import ClosedLoop, Latency, RunConfig
from realtime.geometry import yaw_of
usage, delay, seed, out = sys.argv[1], float(sys.argv[2]), int(sys.argv[3]), sys.argv[4]
world = SCENES["crossing"](); world.start = start_poses("crossing", seed + 1)[seed]
pred = None if usage == "none" else md._predictor("oracle", 0.3, 1)[0]
sim = ClosedLoop(world, RunConfig(seed, 120.0, Latency(model=(delay, 0.05 * delay)), camera="", camera_size=(320, 240)), predictor=pred)
front = sim.core.front; plan = front.plan; rows = []
def watch(now):
    n = plan(now)
    if n is None: return n
    p, v = sim.robot.pose(), sim.robot.velocity()
    W = [[*w.position(), *w.velocity(now)] for w in world.walkers]
    rows.append(dict(t=float(now), pose=[float(x) for x in np.ravel(p)[:3]] if np.ndim(p) == 1 else [*map(float, p[:2, 3]), float(yaw_of(p))], v=[float(x) for x in v], cmd=[float(x) for x in n.command], mode=n.mode.value,
         reason=getattr(n, "reason", ""), prior=None if n.prior is None else [n.prior.reason, round(float(n.prior.weight), 2)], walkers=np.array(W, float).tolist(), limit=float(n.speed_limit), ttc=float(n.time_to_collision), clear=float(n.clearance), note=n.note))
    return n
front.plan = watch
r = sim.run()
print(json.dumps({k: r[k] for k in ("success", "mode", "time_s", "collisions", "min_pedestrian_gap_m")}))
json.dump(rows, open(out, "w"))
