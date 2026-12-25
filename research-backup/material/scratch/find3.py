import sys, json
sys.path.insert(0,'/home/user/G1')
import numpy as np
from realtime.benchmarks.closed_loop_batch import start_poses
from realtime.simulation.closed_loop import ClosedLoop, RunConfig
from realtime.simulation.detector import SimDetector, DetectorConfig
from realtime.simulation.world import SCENES
k=int(sys.argv[1]); w=SCENES['office'](); w.start=start_poses('office',k,seed=11)[k-1]
sim=ClosedLoop(w, RunConfig(k, float(sys.argv[2]), camera='forward', find='extinguisher'), detector=SimDetector(DetectorConfig(looks_like={'carton':'extinguisher'}), k))
last=[None,-9]
def spy():
    s=sim.search; t=sim.robot.t
    if s is None: return
    n=sim.core.map.planner; key=(s.state.value,sim.core.front.nav.mode.value,s.goal_id)
    if key!=last[0] or t-last[1]>10:
        last[0],last[1]=key,t; g=n.goal
        gw=None if g is None or g.position is None else np.round(sim.to_world(g.position),2).tolist()
        tw=None if s.target is None else np.round(sim.to_world(s.target.position[:2]),2).tolist()
        print(f"t={t:6.1f} pos=({sim.robot.pose()[0]:.2f},{sim.robot.pose()[1]:.2f},{sim.robot.pose()[2]:.2f}) {key} goal {gw} target {tw} path {None if n.path is None else (len(n.path), np.round(sim.to_world(n.path[-1][:2]),2).tolist())} note {sim.core.last_nav.note if sim.core.last_nav else ''} exhausted {n.exhausted}",flush=True)
old=sim._background
def bg(): old(); spy()
sim._background=bg
r=sim.run()
print(json.dumps({k:r[k] for k in ('success','mode','time_s','path_m','search')},default=str,indent=0)[:3000])
np.savez(O+'/find3.npz' if (O:='/tmp/claude-0/s/952302915169/scratchpad') else '',trace=np.array(sim.trace),state=sim.core.grid.state,origin=sim.core.grid.origin,T=sim.T_true_map)
