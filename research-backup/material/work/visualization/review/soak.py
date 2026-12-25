"""Long run: a robot walks laps through a fixed building, with a loop correction now and then. RSS must level off."""
import os,sys,time,json,threading,subprocess
import numpy as np
from realtime.runtime.core import RealtimeCore
from realtime.visualization import live
from realtime.visualization.protocol import Type
sys.path.insert(0,'/home/user/G1/realtime/tests')
rss=lambda:int(open('/proc/self/statm').read().split()[1])*4096/1e6
core=RealtimeCore(); v=live.LiveView(core,port=0,min_hits=1); rng=np.random.default_rng(0)
cl=[subprocess.Popen([sys.executable,"-I","../bench.py","client",str(v.port)],stderr=subprocess.DEVNULL)]
from websockets.sync.client import connect
dead=connect(f"ws://127.0.0.1:{v.port}/ws",max_size=None,compression=None)   # never reads and never acknowledges
wall,cpu=[],[]; N=int(sys.argv[1]); x=np.zeros(3)
class B: T_map_odom=np.eye(4); keyframes=[]; current_id=0
b=B()
for k in range(N):
    a=k*.01; c=np.array([12*np.cos(a),8*np.sin(a)])
    p=np.column_stack([rng.uniform(-4,4,(8000,2))+c,rng.integers(0,3,8000)*1.3+rng.normal(0,.01,8000)]).astype(np.float32)
    core.color.insert(p,0,k)
    if k%700==699: T=np.eye(4); T[:2,3]=rng.uniform(-.1,.1,2); core.color.reanchor([T])
    if k%5==0:
        cells=np.column_stack([rng.integers(-300,300,(3000,2)),rng.integers(-1,60,3000)]).astype(np.int32); core.color.erase_cells(cells,.05,k)
    t,u=time.perf_counter(),time.thread_time(); v.update(k*.1); wall.append(time.perf_counter()-t); cpu.append(time.thread_time()-u)
    v.trajectory.add(b,np.array([k*.2,0,0]))
    time.sleep(.004)
    if k%(N//8)==N//8-1: print(k+1,"rss MB %.0f"%rss(),"map MB %.0f"%(core.color.bytes/1e6),v.stats(),"traj",v.trajectory.n,"cpu p50/p95/max",np.round(np.percentile(np.array(cpu)*1e3,[50,95,100]),2),flush=True); cpu.clear()
from test_visualization import Mirror
now=N*.1
while v.table.pending: now+=1; v.update(now); time.sleep(.005)
v.update(now+100)
m=Mirror(v).read(1.0,30); print("client",len(m.points(.4)),"map",len(core.color),"ok",len(m.points(.4))==len(core.color)); print("load",os.getloadavg(),core.lat.summary()["events"])
for c in cl:c.kill()
v.close()
