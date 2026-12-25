import sys
sys.path.insert(0,'/home/user/G1')
import numpy as np
from realtime import _core
from realtime.geometry import yaw_of, wrap, transform, inv
from realtime.simulation.closed_loop import ClosedLoop, RunConfig
from realtime.simulation.detector import SimDetector, DetectorConfig
from realtime.semantic_memory.depth import ViewConfig
from realtime.simulation.world import SCENES
from realtime.navigation.navigator import fill_pinholes
w=SCENES['office']()
sim=ClosedLoop(w, RunConfig(0, 102., camera='forward', camera_size=(320,240), find='extinguisher'), detector=SimDetector(DetectorConfig((0.5,0.05),0.15,looks_like={'carton':'extinguisher'}), 0, ViewConfig(patch=16)))
nav=sim.core.front.nav; old=nav.step; shown=[0]
def box_gap(state, origin, cell, p, yaw, F=.39, R=.24, S=.25):
    y,x=np.nonzero(state>=2)
    q=(np.column_stack([x,y])+.5)*cell+origin-p
    c,s=np.cos(yaw),np.sin(yaw); a=c*q[:,0]+s*q[:,1]; b=-s*q[:,0]+c*q[:,1]
    dx=np.maximum(np.maximum(a-F,-R-a),0); dy=np.maximum(np.abs(b)-S,0)
    d=np.hypot(dx,dy); k=int(np.argmin(d)); return float(d[k]), (float(a[k]),float(b[k]))
def step(now, local, T, velocity, age, *k):
    out=old(now, local, T, velocity, age, *k)
    if out.note=='final turn' and now>95.9 and now-shown[0]>.7:
        shown[0]=now
        state=fill_pinholes(local.state); cell,origin=local.config.cell,local.grid_origin
        p,yaw=T[:2,3],yaw_of(T)
        g=nav.goal; To=inv(nav.guidance.T_map_odom); gp=transform(To,np.array([[*g.position,0.]]))[0,:2]; gy=float(wrap(g.yaw+yaw_of(To)))
        n=20; ys=yaw+wrap(gy-yaw)*np.linspace(0,1,n)
        here=[box_gap(state,origin,cell,p,a) for a in ys]; there=[box_gap(state,origin,cell,gp,a) for a in ys]
        i=np.floor((p-origin)/cell).astype(int); j=np.floor((gp-origin)/cell).astype(int)
        lo=min(here); 
        print(f"t={now:.1f} yaw {yaw:.2f}->{gy:.2f} dist {np.linalg.norm(gp-p):.2f} esdf here {local.esdf[i[1],i[0]]:.2f} there {local.esdf[j[1],j[0]]:.2f} | box gap during the turn: here min {lo[0]:.3f} (now {here[0][0]:.3f}, obstacle at body {np.round(lo[1],2)}), there min {min(there)[0]:.3f} | cmd {np.round(out.command,2)} admissible {nav.stats.get('admissible')} creep {np.round(nav.drift.bias,3)}",flush=True)
        c=nav.cfg.local; pose=np.array([*p,yaw]); c.explain=True; c.creep=nav.drift.bias
        g2=_core.Grid(state, local.esdf, cell, origin)
        r=_core.plan_local(g2, pose, np.asarray(velocity,float), None, [], None, 0.0, 0.0, gy, c, age); c.explain=False
        T_=np.array(r.table); T_=T_[np.argsort(T_[:,3])]
        z=T_[(T_[:,0]==0)&(T_[:,1]==0)]; z=z[np.argsort(z[:,2])]
        print('     vel',np.round(velocity,3),'age',round(age,3),'chosen',np.round(r.command,3),'ttc',round(r.time_to_collision,2))
        print('     turn-only rows [wz score heading clear miss mincl]:', ' '.join('[%.2f %.3f %.3f %.3f %.2f %.3f]'%(q[2],q[3],q[5],q[6],q[7],q[8]) for q in z))
        np.savez('/tmp/claude-0/s/952302915169/scratchpad/turn_%d.npz'%int(now*10), state=state, esdf=local.esdf, origin=origin, cell=cell, pose=pose, gy=gy, vel=np.asarray(velocity,float), age=age, creep=np.asarray(nav.drift.bias))
    return out
nav.step=step
c=nav.cfg.local
print('footprint', c.footprint, 'margin', c.margin, 'goal_radius', nav.cfg.goal_radius, 'yaw tol', nav.cfg.goal_yaw_tolerance)
sim.run()
