import sys, numpy as np
from realtime.benchmarks.fault_matrix import poses
from realtime.simulation.closed_loop import ClosedLoop, Fault, RunConfig
from realtime.simulation.world import SCENES
scene, a, dur, end = sys.argv[1], float(sys.argv[2]), float(sys.argv[3]), float(sys.argv[4])
w = SCENES[scene]()
if len(sys.argv) > 5: w.start = eval(sys.argv[5])
sim = ClosedLoop(w, RunConfig(0, end, faults=(Fault("legs_stuck", a, dur),)))
f, old = sim.core.front, sim.core.front.on_scan
last = [0.0]
def on_scan(scan):
    out, p = old(scan)
    if out is not None and out.t - last[0] > 0.45 and out.t > a - 1:
        last[0] = out.t
        r, v = out.lio, sim.robot.velocity()
        s = f.last_safety
        print(f"{out.t:6.2f} true speed {np.hypot(*v[:2]):.2f} dispute {np.linalg.norm(r.dispute):.2f} disputed {bool(r.disputed)} conflict {bool(r.conflict)} sigma {f.drift_sigma:.2f} {s.state.value} {s.reasons} cmd {np.round(s.command, 2)}", flush=True)
    return out, p
f.on_scan = on_scan
r = sim.run()
print(r["odometry"], r["mode"])
