import sys; S=sys.argv[8] if len(sys.argv)>8 else '/home/user/G1'; sys.path.insert(0,S)
import numpy as np
from realtime.simulation.closed_loop import ClosedLoop, RunConfig
from realtime.simulation.world import SCENES
from realtime.geometry import yaw_of, transform, inv
scene,seed,x,y,yaw,T0,T1=sys.argv[1],int(sys.argv[2]),*map(float,sys.argv[3:8])
np.set_printoptions(precision=2,suppress=True,linewidth=200)
w=SCENES[scene](); w.start=(x,y,yaw)
sim=ClosedLoop(w,RunConfig(seed,T1,progress=False))
nav=sim.core.front.nav; orig=nav.step
def step(now,local,T,v,age,*a,**k):
    out=orig(now,local,T,v,age,*a,**k)
    t=sim.robot.t
    if T0<t:
        p=sim.robot.pose(); s=sim.core.last_safety
        M=sim.T_true_map if hasattr(sim,'T_true_map') else np.eye(4)
        ln=f"{t:6.2f} pos {p[0]:.2f} {p[1]:.2f} {p[2]:.2f} v {np.round(v,2)} cmd {np.round(out.command,2)} exec {np.round(s.command,2)} ttc {out.time_to_collision:.1f} {s.reasons} |"
        for q in sim.world.walkers:
            d=np.linalg.norm(q.position()-p[:2])
            if d<4: ln+=f" WALK {np.round(q.position(),2)} v {np.round(q.velocity(t),2)} d {d:.2f}"
        for tr in local.tracks:
            P=transform(M,np.array([[*tr.position,0.]]))[0,:2]; V=M[:2,:2]@np.asarray(tr.velocity)
            if np.linalg.norm(P-p[:2])<4: ln+=f" TRK{tr.id} {P} v {V} hits {tr.hits} r {tr.radius:.2f} age {now-tr.t:.2f}"
        print(ln,flush=True)
    return out
nav.step=step
sim.run()
