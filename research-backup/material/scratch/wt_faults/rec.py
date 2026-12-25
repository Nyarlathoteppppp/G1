"""Records what the odometry receives in closed-loop runs with an outage, and the truth. argv: out dir, kinds, durations, scenes, number of start poses, begin times"""
import pickle, sys, numpy as np
from pathlib import Path
from realtime.benchmarks.closed_loop_batch import start_poses
from realtime.simulation.closed_loop import ClosedLoop, Fault, RunConfig
from realtime.simulation.world import SCENES
out, kinds, durations, scenes, n, begins = Path(sys.argv[1]), sys.argv[2].split("+"), [float(x) for x in sys.argv[3].split(",")], sys.argv[4].split(","), int(sys.argv[5]), [float(x) for x in sys.argv[6].split(",")]
out.mkdir(exist_ok=True)
for scene in scenes:
    starts = start_poses(scene, n)
    for k, start in enumerate(starts):
        for a in begins:
            for d in durations:
                name = out / f"{scene}_{k}_{a:g}_{d:g}_{'+'.join(kinds)}.pkl"
                if name.exists(): continue
                w = SCENES[scene](); w.start = start
                sim = ClosedLoop(w, RunConfig(k, a + d + 2.6, faults=tuple(Fault(x, a, d) for x in kinds)))
                ev, f = [], sim.core.front
                imu, feet, scan = f.on_imu, f.on_feet, f.on_scan
                def on_imu(rows): ev.append(("imu", np.array(rows))); imu(rows)
                def on_feet(t, q, *r): ev.append(("feet", t, np.array(q))); feet(t, q, *r)
                def on_scan(s): ev.append(("scan", s, sim._true_pose(s.t_end))); return scan(s)
                f.on_imu, f.on_feet, f.on_scan = on_imu, on_feet, on_scan
                sim.run()
                pickle.dump(dict(events=ev, t0=a, t1=a + d, name=name.stem), open(name, "wb"))
                print(name.stem, len(ev), flush=True)
