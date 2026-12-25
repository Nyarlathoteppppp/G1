import sys; sys.path.insert(0,'/home/user/G1')
import numpy as np
from realtime.simulation.closed_loop import ClosedLoop, RunConfig
from realtime.simulation.world import SCENES
from realtime.geometry import yaw_of, transform, inv
scene,seed,x,y,yaw,T0,T1=sys.argv[1],int(sys.argv[2]),*map(float,sys.argv[3:8])
w=SCENES[scene](); w.start=(x,y,yaw)
sim=ClosedLoop(w,RunConfig(seed,T1,progress=False))
nav=sim.core.front.nav; orig=nav.step; last=[0]
def step(now,local,T,v,age,*a,**k):
    out=orig(now,local,T,v,age,*a,**k)
    t=sim.robot.t
    if T0<t and t-last[0]>0.5:
        last[0]=t; p=sim.robot.pose(); s=sim.core.last_safety
        print(f"{t:5.1f} pos {p[0]:.2f} {p[1]:.2f} {p[2]:.2f} clr {w.clearance(p):.2f} {out.mode.value:8} cmd {np.round(out.command,2)} exec {np.round(s.command,2)} c {out.clearance:.2f} ttc {out.time_to_collision:.1f} best {nav._best:.2f} since {now-nav._best_t:.1f} drift {np.round(nav.drift.bias,3)} adm {nav.stats.get('admissible')} {out.note} {s.reasons} {'route %d'%len(out.global_path) if out.global_path is not None else 'no route'}",flush=True)
    return out
nav.step=step
sim.run()
L=sim.core.local
np.savez('/tmp/claude-0/s/952302915169/scratchpad/dbg_start.npz',state=L.state,esdf=L.esdf,origin=np.asarray(L.grid_origin),cell=L.config.cell,pose=sim.robot.pose(),T=sim.T_true_map,Tmo=sim.core.backend.T_map_odom,path=sim.core.nav._path if sim.core.nav._path is not None else np.zeros((0,2)), grid=sim.core.grid.state, gorigin=sim.core.grid.origin)
