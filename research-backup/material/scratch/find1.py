import sys, json, time
sys.path.insert(0,'/home/user/G1')
import numpy as np
from realtime.simulation.closed_loop import ClosedLoop, RunConfig
from realtime.simulation.detector import SimDetector, DetectorConfig
from realtime.simulation.world import SCENES
seed=int(sys.argv[1]) if len(sys.argv)>1 else 0
w=SCENES['office']()
sim=ClosedLoop(w, RunConfig(seed, 240.0, camera='forward', find='extinguisher', progress=True), detector=SimDetector(DetectorConfig(looks_like={'carton':'extinguisher'}), seed))
r=sim.run()
print(json.dumps({k:r[k] for k in ('success','mode','time_s','path_m','collisions','min_clearance_m','wall_s','search')},default=str,ensure_ascii=False,indent=1))
t=sim.core.map.things
print(len(t),'things',t.nbytes,'bytes'); 
for i in range(len(t)): print(t.id[i],np.round(t.position[i],2),round(float(t.size[i]),2),t.views[i])
print(sim.core.lat.table())
np.savez('/tmp/claude-0/s/952302915169/scratchpad/find1.npz',trace=np.array(sim.trace))
