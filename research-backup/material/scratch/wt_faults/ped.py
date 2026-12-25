"""Robot and people around a contact. argv: scene, start, kind, begin, duration, from, to"""
import sys, numpy as np
from realtime.simulation.closed_loop import ClosedLoop, Fault, RunConfig
from realtime.simulation.world import SCENES
scene, start, kind = sys.argv[1], eval(sys.argv[2]), sys.argv[3]
a, d, t0, t1 = map(float, sys.argv[4:8])
w = SCENES[scene](); w.start = start
faults = () if kind == "none" else (Fault(kind, a, d),)
sim = ClosedLoop(w, RunConfig(0, t1, faults=faults, patience=15.0))
if kind in ("state_loss",) and d > 1: sim.at(a + d + 2.0, setattr, sim.run_cfg, "rearm", True)
old = sim._execute if hasattr(sim, "_execute") else None
f = sim.core.front
plan = f.plan
last = [0.0]
def traced(now, *r, **k):
    out = plan(now, *r, **k)
    if out is not None and t0 <= now <= t1 and now - last[0] > 0.24:
        last[0] = now
        T = np.asarray(sim._true_pose(now)) @ np.linalg.inv(np.asarray(__import__("realtime.config", fromlist=["g1"]).g1.T_BODY_IMU))
        p, yaw = T[:2, 3], np.arctan2(T[1, 0], T[0, 0])
        nav = f.last_nav
        ppl = []
        for q in sim.world.walkers:
            e = np.asarray(q.position()[:2]) - p
            c, s = np.cos(yaw), np.sin(yaw)
            ppl.append(f"({c*e[0]+s*e[1]:5.2f},{-s*e[0]+c*e[1]:5.2f})")
        print(f"{now:6.2f} at ({p[0]:.2f},{p[1]:.2f}) yaw {np.degrees(yaw):6.1f} v {np.round(sim.robot.velocity()[:2],2)} cmd {np.round(nav.command,2) if hasattr(nav,'command') else ''} {nav.mode.value} '{nav.note}' {f.last_safety.state.value} {f.last_safety.reasons} moving {len(nav.tracks) if hasattr(nav,'tracks') else ''} people in body frame {' '.join(ppl)}", flush=True)
    return out
f.plan = traced
r = sim.run()
print({k: r[k] for k in ("mode", "time_s", "goal_distance_m")}, r.get("contacts"))
