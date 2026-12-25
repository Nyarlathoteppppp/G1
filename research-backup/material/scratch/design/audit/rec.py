"""Full simulation of one start with everything the comparison needs. rec.py OUTDIR SEED [SEED ...] [--end T]"""
import argparse, pickle, time, sys
import numpy as np
from realtime import _core
from realtime.benchmarks.closed_loop_batch import start_poses
from realtime.simulation.closed_loop import ClosedLoop, RunConfig
from realtime.simulation.world import SCENES
from realtime.geometry import inv, transform, yaw_of

ap = argparse.ArgumentParser(); ap.add_argument("out"); ap.add_argument("seeds", type=int, nargs="+"); ap.add_argument("--end", type=float, default=90.0); a = ap.parse_args()
poses = start_poses("crossing", max(a.seeds) + 1)
for seed in a.seeds:
    t0 = time.time()
    w = SCENES["crossing"](); w.start = poses[seed]
    sim = ClosedLoop(w, RunConfig(seed, a.end, progress=False)); calls = []
    front = sim.core.front; nav = front.nav; step = nav.step
    blind_limit = nav._blind_limit; last = {}
    def spy_blind(blind, pose):
        v = blind_limit(blind, pose); last["blind"] = v; return v
    nav._blind_limit = spy_blind
    def spy(now, local, T, velocity, age, prediction=None, released=None, free=True):
        last.clear()
        out = step(now, local, T, velocity, age, prediction, released, free)
        true = sim.robot.pose(); e = np.array([*T[:2, 3], yaw_of(T)]); c = local.config.cell
        # frame of the odometry in the world, from the true pose at the time of the scan is not needed: use T_true_odom
        G = sim.T_true_odom
        def world(p): return None if G is None else transform(G, np.array([[p[0], p[1], 0.0]]))[0, :2]
        R = None if G is None else G[:2, :2]
        k = np.floor((e[:2] - local.grid_origin) / c).astype(int); r = 50
        x0, y0 = max(0, k[0] - r), max(0, k[1] - r)
        g = np.s_[y0:k[1] + r, x0:k[0] + r]
        calls.append(dict(t=now, true=true, vtrue=sim.robot.velocity(), pose=e, vel=np.array(velocity), age=age, scan=local.t, cmd=out.command.copy(), mode=out.mode.value, note=out.note, limit=out.speed_limit,
                          clear=out.clearance, ttc=out.time_to_collision, blind=last.get("blind", np.inf), adm=nav.stats.get("admissible"), free=free, released=None if released is None else np.array(released),
                          tracks=[(world(q.position), R @ q.velocity if R is not None else None, q.radius, q.hits, q.t, float(np.trace(np.asarray(q.covariance)[2:, 2:]))) for q in local.tracks],
                          walkers=[(q.position().copy(), q.velocity(now).copy()) for q in w.walkers], state=local.state[g].copy(), esdf=(np.minimum(local.esdf[g], 60) * 1000).astype(np.uint16), origin=np.asarray(local.grid_origin) + np.array([x0, y0]) * c,
                          blind_pts=np.asarray(local.blind).copy(), recov=nav._recoveries, best=nav._best, path=None if out.global_path is None else np.asarray(out.global_path).copy(),
                          exec=sim.robot.command.copy()))
        return out
    nav.step = spy
    r = sim.run()
    keep = {k: r[k] for k in ("mode", "time_s", "path_m", "collisions", "fallen", "min_pedestrian_gap_m", "goal_distance_m")}
    pickle.dump(dict(seed=seed, start=w.start, result=keep, calls=calls, trace=np.array(sim.trace), gate=sim.gate, executed=sim.executed, T_true_odom=sim.T_true_odom, timeline=sim.timeline, events=sim.core.safety.events), open(f"{a.out}/{seed}.pkl", "wb"))
    print(seed, keep, round(time.time() - t0, 1), "s", flush=True)
