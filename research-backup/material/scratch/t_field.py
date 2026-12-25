import sys; sys.path.insert(0,'/home/user/G1')
import numpy as np, time
from realtime.safety.supervisor import SafetySupervisor
s=SafetySupervisor(); z=np.full(400,1.0)
def wall(p,q): u=np.linspace(0,1,400)[:,None]; return np.column_stack([np.array(p)+(np.array(q)-np.array(p))*u,z])
def show(n,pts,cmds):
    for c in cmds: print(f'{n:28} cmd {c} free {s.free_distance(pts,np.array(c,float)):.3f}')
show('wall ahead 1.0',wall((1,-1),(1,1)),[(.3,0,0),(.3,.1,0),(0,.15,0),(-.15,0,0)])
show('wall right 0.27',wall((-2,-.27),(2,-.27)),[(.3,0,0),(.3,.1,0),(.3,-.1,0),(0,-.15,0),(0,.15,0),(.3,0,.3),(.3,0,-.3)])
show('wall right 0.22 (touching)',wall((-2,-.22),(2,-.22)),[(.3,0,0),(.3,.1,0),(.3,-.1,0),(0,.15,0)])
g=np.vstack([wall((-2,-.36),(2,-.36)),wall((-2,.36),(2,.36))]); show('gap 0.72',g,[(.3,0,0),(.3,.03,0),(.3,.1,0)])
r=lambda a:np.array([[np.cos(a),-np.sin(a),0],[np.sin(a),np.cos(a),0],[0,0,1]])
for d in (3,6,10,15): show(f'gap 0.72 turned {d} deg',g@r(np.radians(d)).T,[(.3,0,0),(.3,0,-.2)])
P=np.random.default_rng(0).uniform([-5,-5,0],[5,5,2],(20000,3)); t=time.perf_counter(); [s.free_distance(P,np.array([.3,.1,.1])) for _ in range(50)]; print('ms',(time.perf_counter()-t)*20)
