import sys, json
sys.path.insert(0,'/home/user/G1')
import numpy as np
from realtime.simulation.closed_loop import ClosedLoop, RunConfig
from realtime.simulation.detector import SimDetector, DetectorConfig
from realtime.semantic_memory.depth import ViewConfig
from realtime.simulation.world import SCENES
seed,t0,t1=int(sys.argv[1]),float(sys.argv[2]),float(sys.argv[3])
w=SCENES['office']()
sim=ClosedLoop(w, RunConfig(seed, t1, camera='forward', camera_size=(320,240), find='extinguisher'), detector=SimDetector(DetectorConfig((0.5,0.05),0.15,looks_like={'carton':'extinguisher'}), seed, ViewConfig(patch=16)))
last=[None,-9]
old=sim._background
def bg():
    old(); s=sim.search; t=sim.robot.t
    if s is None or t<t0: return
    n=sim.core.map.planner; ln=sim.core.last_nav
    key=(s.state.value,sim.core.front.nav.mode.value,s.goal_id,ln.note if ln else '')
    if key!=last[0] or t-last[1]>2:
        last[0],last[1]=key,t; g=n.goal; p=sim.robot.pose()
        gw=None if g is None or g.position is None else np.round(sim.to_world(g.position),2).tolist()+[None if g.yaw is None else round(float(g.yaw),2)]
        print(f"t={t:6.1f} pos=({p[0]:.2f},{p[1]:.2f},{p[2]:.2f}) {key} goal {gw} cmd {None if ln is None else np.round(ln.command,2).tolist()} clear {None if ln is None else round(float(ln.clearance),2)} path {None if n.path is None else len(n.path)} sup {sim.core.last_safety.state.value if sim.core.last_safety else None} {sim.core.last_safety.reasons if sim.core.last_safety else ''}",flush=True)
sim._background=bg
r=sim.run()
for e in r['search']['log']: print(e)
