import sys; sys.path.insert(0,'/home/user/G1')
import numpy as np
from realtime import _core
from realtime.simulation.closed_loop import ClosedLoop, RunConfig
from realtime.simulation.world import SCENES
import realtime.navigation.navigator as N
scene,seed,x,y,yaw,T1=sys.argv[1],int(sys.argv[2]),*map(float,sys.argv[3:7])
w=SCENES[scene](); w.start=(x,y,yaw)
sim=ClosedLoop(w,RunConfig(seed,T1,progress=False)); keep={}
orig=_core.plan_local
def spy(*a,**k): keep['a']=a; keep['k']=k; return orig(*a,**k)
class C: pass
proxy=type('P',(),{})()
for n in dir(_core):
    if not n.startswith('__'): setattr(proxy,n,getattr(_core,n))
proxy.plan_local=spy; N._core=proxy
sim.run()
a=list(keep['a']); cfg=a[9]; cfg.explain=True
r=orig(*a); t=r.table
print('pose',np.round(a[1],3),'vel',np.round(a[2],3),'best',np.round(r.command,3),r.score,'true',np.round(sim.robot.pose(),3))
o=np.argsort(t[:,3])
print('   vx    vy    wz  score  goal  head  clear  miss minclr'); print(np.round(t[o[:12]],3)); 
print('straight-ish'); m=(abs(t[:,1])<.01)&(t[:,0]>0.05)&(t[:,0]<0.2); q=t[m]; print(np.round(q[np.argsort(q[:,2])],3))
f=a[3]
np.savez('/tmp/claude-0/s/952302915169/scratchpad/dbg_table.npz',field=f,pose=a[1])
L=sim.core.local; org=np.asarray(a[0].origin) if hasattr(a[0],'origin') else None
import math
o=np.asarray(keep['o']) if 'o' in keep else np.asarray(L.grid_origin); c=L.config.cell
def S(px,py):
    i=int(np.floor((px-o[0])/c)); j=int(np.floor((py-o[1])/c)); return f[j,i]
p=a[1]
print('field at robot',S(*p[:2]),'ring 0.5:')
for k in range(16):
    an=k*math.pi/8; print(f'{an:5.2f} ({np.degrees(an-p[2]):6.0f} deg off) {S(p[0]+.5*math.cos(an),p[1]+.5*math.sin(an)):8.2f}  at .3 {S(p[0]+.3*math.cos(an),p[1]+.3*math.sin(an)):8.2f}')
g=math.pi-2.593
print('gap direction in odom',g,' profile across the gap:')
for s in np.arange(-.35,.36,.05):
    q=p[:2]+s*np.array([-math.sin(g),math.cos(g)]); print(f'{s:5.2f} {S(*q):8.2f} esdf', end=' '); 
    i=int(np.floor((q[0]-o[0])/c)); j=int(np.floor((q[1]-o[1])/c)); print(f'{L.esdf[j,i]:.2f}')
