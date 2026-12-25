import sys, json
sys.path.insert(0, sys.argv[1])
import numpy as np
from pathlib import Path
from realtime.benchmarks.closed_loop_batch import start_poses
from realtime.simulation.closed_loop import ClosedLoop, RunConfig
from realtime.simulation.detector import SimDetector, DetectorConfig
from realtime.simulation.world import SCENES
k=int(sys.argv[2]); out=Path(sys.argv[3])
w=SCENES['office']()
if k: w.start=start_poses('office',k,seed=11)[k-1]
sim=ClosedLoop(w, RunConfig(k, 240.0, camera='forward', find='extinguisher'), detector=SimDetector(DetectorConfig(looks_like={'carton':'extinguisher'}), k))
r=sim.run()
sim.core.map.save(out/f'map{k}'); np.savez(out/f'map{k}_truth.npz', T_true_map=sim.T_true_map, trace=np.array(sim.trace), start=w.start)
print(k, w.start, r['success'], r['time_s'], r['path_m'], r['search']['state'], len(sim.core.backend.keyframes),'keyframes', 'map err cm', r['map_error_cm'], r['search']['log'])
