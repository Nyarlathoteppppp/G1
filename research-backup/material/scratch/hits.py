import sys; sys.path.insert(0,'/home/user/G1')
import numpy as np, json
from realtime.simulation.world import SCENES
O='/tmp/claude-0/s/952302915169/scratchpad'
np.set_printoptions(precision=2,suppress=True,linewidth=180)
for l in open(sys.argv[1]):
    try: r=json.loads(l)
    except Exception: continue
    if 'runs' in r or not r['collisions'] or r['time_s']<1: continue
    tr=np.load(f"{sys.argv[2]}/crossing_{r['seed']}.npz")['trace']
    for tc,who in r['collisions']:
        w=SCENES['crossing']().walkers[int(who[-1])]
        def pos(t):
            w.s=(max(0,t-w.start)*w.speed)%w._l[-1]; return w.position()
        print('seed',r['seed'],who,'t',tc)
        for dt in (4,3,2.5,2,1.5,1,.5,.2,0):
            i=np.argmin(abs(tr[:,0]-(tc-dt))); t,x,y,yaw=tr[i,:4]; p=pos(t); d=p-[x,y]; v=(pos(t+.05)-pos(t-.05))/.1
            c,s=np.cos(yaw),np.sin(yaw); rel=np.array([c*d[0]+s*d[1],-s*d[0]+c*d[1]]); rv=np.array([c*v[0]+s*v[1],-s*v[0]+c*v[1]])
            print(f'   -{dt:3.1f}s robot ({x:5.2f},{y:5.2f}) yaw {yaw:5.2f} v {tr[i,4:7]} cmd {tr[i,7:10]} ttc {tr[i,11]:.1f} | person ahead {rel[0]:5.2f} left {rel[1]:5.2f} moving {rv} gap {np.hypot(*d)-.22:.2f}')
