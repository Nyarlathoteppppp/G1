import time,numpy as np
from realtime.visualization import live
from realtime.runtime.core import RealtimeCore
core=RealtimeCore();rng=np.random.default_rng(0)
g=np.stack(np.meshgrid(np.arange(-37,37,.05)+.02,np.arange(-37,37,.05)+.02),-1).reshape(-1,2)
n=len(g);xyz=np.concatenate([np.column_stack([g,np.full(n,z)+.3*np.sin(g[:,0]/3)]) for z in (0.,3.)]).astype(np.float32);n=len(xyz)
col=np.clip(np.column_stack([.4+.3*np.sin(xyz[:,0]),.4+.3*np.cos(xyz[:,1]),np.full(n,.3)]),0,1).astype(np.float32)
core.color.load(xyz,col,np.ones(n,np.float32),np.full(n,3),np.full(n,3),np.zeros(n))
v=live.LiveView(core,port=8840,budget_ms=50,source="合成大地图");t=0
while 1:
    v.update(t);t+=.1;time.sleep(.02)
    if not v.table.pending: print("ready",v.points,flush=True);time.sleep(100);break
