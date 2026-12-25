"""Runs one task of realtime.benchmarks.find_object and writes down everything the navigator has seen.
   rec.py TASK SEED [--t0 A --t1 B] [--max-time T] [--maps DIR] [--out FILE.pkl] [--print-every S]"""
import argparse, json, pickle, zlib, os
from pathlib import Path
import numpy as np
from realtime.benchmarks.closed_loop_batch import start_poses
from realtime.benchmarks.find_object import make_detector, OTHER_PLACE
from realtime.config import g1
from realtime.simulation.world import SCENES
from realtime.runtime.core import RealtimeCore
from realtime.simulation.closed_loop import ClosedLoop, RunConfig
from realtime.geometry import transform, yaw_of

ap = argparse.ArgumentParser()
ap.add_argument("task"); ap.add_argument("seed", type=int)
ap.add_argument("--t0", type=float, default=0); ap.add_argument("--t1", type=float, default=1e9)
ap.add_argument("--max-time", type=float, default=240.0); ap.add_argument("--maps", default="/tmp/claude-0/s/952302915169/scratchpad/wt_find/maps")
ap.add_argument("--out"); ap.add_argument("--save", action="store_true"); ap.add_argument("--quiet", action="store_true")
ap.add_argument("--log")
a = ap.parse_args()
A = dict(detector="sim", latency=0.5, miss=0.15, threads=1)
world = SCENES["office"]()
if a.task != "new":
    world.start = start_poses("office", a.seed + 1, seed=7)[a.seed]
if a.task == "moved":
    for i in world.items:
        if i.label == world.target:
            i.center = (*OTHER_PLACE, i.center[2])
d = Path(a.maps, str(a.seed))
stored = str(d) if a.task in ("again", "moved") else None
truth = np.load(d / "truth.npy") if stored else None
core = RealtimeCore(g1.core_config(), stored=stored)
sim = ClosedLoop(world, RunConfig(a.seed, a.max_time, camera="forward", camera_size=(320, 240), find="extinguisher"), core, detector=make_detector(A, a.seed), T_true_map=truth)
rec, last = [], [None, -9.0]
nav0 = core.front.nav.step.__func__


def pack_view(v):
    return dict(t=v.t, state=zlib.compress(v.state.tobytes(), 1), esdf=zlib.compress(v.esdf.astype(np.float32).tobytes(), 1), shape=v.state.shape, origin=np.array(v.grid_origin), cell=v.config.cell,
                moving_speed=v.config.moving_speed, tracks=[dict(position=np.array(t.position), velocity=np.array(t.velocity), radius=t.radius, hits=t.hits, t=t.t, cov=np.array(t.covariance)) for t in v.tracks], blind=np.array(v.blind))


def step(self, now, local, T, v, age, prediction=None, released=None):
    out = nav0(self, now, local, T, v, age, prediction, released)
    s, g, p = sim.search, self.guidance, sim.robot.pose()
    gw = None
    if self.goal is not None and self.goal.position is not None and sim.T_true_map is not None:
        gw = (*np.round(sim.to_world(self.goal.position), 2).tolist(), None if self.goal.yaw is None else round(float(self.goal.yaw + yaw_of(sim.T_true_map)), 2))
    r = dict(t=now, pose=p.copy(), q=np.array([*T[:2, 3], yaw_of(T)]), v=np.array(v), age=age, search=None if s is None else s.state.value, goal_id=None if self.goal is None else self.goal.id, goal=gw,
             goal_map=None if self.goal is None or self.goal.position is None else (*self.goal.position, self.goal.yaw), mode=out.mode.value, note=out.note, cmd=out.command.copy(), limit=out.speed_limit, clear=out.clearance,
             ttc=out.time_to_collision, best=self._best, best_t=self._best_t, recoveries=self._recoveries, recovery=self._recovery, blocked=self._blocked_since, replan=self.replan, give_up=self.give_up,
             safety=None if core.last_safety is None else core.last_safety.state.value, reasons=() if core.last_safety is None else core.last_safety.reasons, released=None if released is None else np.array(released), bias=self.drift.bias.copy())
    if a.t0 <= now <= a.t1:
        r.update(local=pack_view(local), T=T.copy(), path=None if g.path is None else np.array(g.path), T_map_odom=g.T_map_odom.copy(), gt=g.t, T_true_map=None if sim.T_true_map is None else sim.T_true_map.copy(), exhausted=g.exhausted)
        key = (r["search"], r["goal_id"], r["mode"], r["note"])
        if not a.quiet and (key != last[0] or now - last[1] >= 2.0):
            last[0], last[1] = key, now
            print(f"t={now:6.1f} ({p[0]:6.2f},{p[1]:6.2f},{p[2]:5.2f}) {r['search']} #{r['goal_id']} {gw} {r['mode']}/{r['note']} cmd {np.round(out.command, 2).tolist()} lim {out.speed_limit:.2f} clr {out.clearance:.2f} ttc {out.time_to_collision:.1f} rec {self._recoveries} best {self._best:.2f} "
                  f"path {None if g.path is None else len(g.path)} {r['safety']} {r['reasons']} rel {None if released is None else np.round(released, 2).tolist()}", flush=True)
    rec.append(r)
    return out


type(core.front.nav).step = step
r = sim.run()
s = r["search"]
row = {"task": a.task, "seed": a.seed, "start": list(world.start), **{k: r[k] for k in ("success", "time_s", "path_m", "collisions", "fallen", "min_clearance_m", "wall_s")},
       **{k: s.get(k) for k in ("state", "duration_s", "error_m", "robot_to_thing_m", "ruled_out", "things", "score")}, "map_error_cm": r["map_error_cm"], "log": s.get("log")}
print(json.dumps(row, ensure_ascii=False, default=str))
if a.log:
    open(a.log, "a").write(json.dumps(row, ensure_ascii=False, default=str) + "\n")
if a.out:
    pickle.dump(dict(rec=rec, log=s["log"], row=row, world=world.name), open(a.out, "wb"))
if a.save and a.task == "new" and r["success"]:
    d.mkdir(parents=True, exist_ok=True)
    core.map.save(d)
    np.save(d / "truth.npy", sim.T_true_map)
