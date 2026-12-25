"""Replays one closed-loop run and logs, at every plan, what the planner knew about the people and what else it could have done.
   trace.py SEED END FROM OUT.pkl [--scene S]"""
import argparse, pickle
import numpy as np
from realtime import _core
from realtime.benchmarks.closed_loop_batch import start_poses
from realtime.simulation.closed_loop import ClosedLoop, RunConfig
from realtime.simulation.world import SCENES
ap = argparse.ArgumentParser(); ap.add_argument("seed", type=int); ap.add_argument("end", type=float); ap.add_argument("since", type=float); ap.add_argument("out"); ap.add_argument("--scene", default="crossing"); a = ap.parse_args()
w = SCENES[a.scene](); w.start = start_poses(a.scene, a.seed + 1)[a.seed]
sim = ClosedLoop(w, RunConfig(a.seed, a.end, progress=False)); calls = []
plan, disc, made = _core.plan_local, _core.MovingDisc, {}
def MovingDisc(p, v, r, sv):
    m = disc(p, v, r, sv); made[id(m)] = (m, np.array(p), np.array(v), r, sv); return m
def spy(grid, pose, velocity, field, moving, reference, limit, distance, heading, config, age, *more):
    t = sim.robot.t
    config.explain = t >= a.since
    r = plan(grid, pose, velocity, field, moving, reference, limit, distance, heading, config, age, *more)
    true = sim.robot.pose(); e = np.asarray(pose); d = true[2] - e[2]; c, s = np.cos(d), np.sin(d); R = np.array([[c, -s], [s, c]])
    calls.append(dict(t=t, true=true, vtrue=sim.robot.velocity(), pose=e, velocity=np.array(velocity), command=np.array(r.command), contact=r.time_to_contact, limit=limit, distance=distance, age=age, score=r.score,
                      moving=[(R @ (made[id(m)][1] - e[:2]) + true[:2], R @ made[id(m)][2], *made[id(m)][3:]) for m in moving], table=np.array(r.table) if config.explain else None,
                      more=more, walkers=[(k.position().copy(), k.velocity(t).copy()) for k in w.walkers], sent=sim.robot.command.copy(), mode=sim.core.nav.mode.value))
    made.clear()
    return r
_core.plan_local, _core.MovingDisc = spy, MovingDisc
r = sim.run()
pickle.dump(dict(seed=a.seed, start=w.start, result={k: r[k] for k in ("mode", "time_s", "path_m", "collisions", "fallen", "min_pedestrian_gap_m", "goal_distance_m")}, calls=calls), open(a.out, "wb"))
print({k: r[k] for k in ("mode", "time_s", "collisions", "fallen", "min_pedestrian_gap_m")})
