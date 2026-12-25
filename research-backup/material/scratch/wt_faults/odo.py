"""Odometry through a fault: argv scene, start (tuple), kinds (comma), begin, duration, end, [value]"""
import sys, numpy as np
from realtime.simulation.closed_loop import ClosedLoop, Fault, RunConfig
from realtime.simulation.world import SCENES
from realtime.geometry import inv, rotation_angle
scene, start, kinds, a, d, end = sys.argv[1], eval(sys.argv[2]), sys.argv[3].split(","), *map(float, sys.argv[4:7])
seed = int(sys.argv[7]) if len(sys.argv) > 7 else 0
w = SCENES[scene](); w.start = start
sim = ClosedLoop(w, RunConfig(seed, end, faults=tuple(Fault(k, a, d) for k in kinds)))
sim.at(a + d + 2.0, setattr, sim.run_cfg, "rearm", True)
f, last = sim.core.front, [0.0]
old = f.on_scan
def on_scan(scan):
    out, p = old(scan)
    if out is not None and (out.t - last[0] > 0.95 or a - 0.35 < out.t < a + d + 1.0) and out.t > a - 1.5:
        last[0] = out.t
        r = out.lio
        G = sim._true_pose(out.t)
        E = inv(G) @ sim.T_true_odom @ np.asarray(r.T_world_imu) if sim.T_true_odom is not None else np.eye(4)
        e_body = E[:3, 3]
        s = f.last_safety
        print(f"{out.t:6.2f} err {np.linalg.norm(E[:3,3])*100:6.1f} cm (x {e_body[0]*100:6.1f} y {e_body[1]*100:6.1f}) yaw {np.degrees(rotation_angle(E[:3,:3])):.2f} deg sigma {r.position_sigma:.3f} drift {f.drift_sigma:.3f} match {r.inlier_ratio if hasattr(r,'inlier_ratio') else r.matched} rms {r.normalized_rms:.2f} rejected {r.rejected} disp {np.linalg.norm(r.dispute):.2f} {bool(r.disputed)} v {np.linalg.norm(np.asarray(r.velocity)) if hasattr(r,'velocity') else 0:.2f} true v {np.hypot(*sim.robot.velocity()[:2]):.2f} {s.state.value} {s.reasons} packet {p is not None and p.trusted}", flush=True)
    return out, p
f.on_scan = on_scan
r = sim.run()
print({k: r[k] for k in ("mode", "time_s", "goal_distance_m", "map_error_cm", "odometry")})
