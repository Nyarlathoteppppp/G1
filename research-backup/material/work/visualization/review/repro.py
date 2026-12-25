import sys,time,threading,struct,os
import numpy as np
from realtime.visualization import live, protocol as pr
from realtime.visualization.protocol import Type
from realtime.runtime.core import RealtimeCore
sys.path.insert(0,'/home/user/G1/realtime/tests')
from test_visualization import Mirror,floor,flush
import logging; logging.disable(logging.CRITICAL)
def fresh(**k):
    c=RealtimeCore(); return c, live.LiveView(c,port=0,budget_ms=50,min_hits=1,**k)
def t_nan():
    c,v=fresh(); a=Mirror(v); floor(c,0,2)
    v._status=lambda now: {"x":float('nan')}
    v.update(0.); a.read(); 
    del v._status
    flush(v,1.); a.read(); print("A nan status: client points",len(a.points(.4)),"map",len(c.color)); v.close()
def t_del():
    c,v=fresh(); a=Mirror(v); floor(c,0,2); now=flush(v,0.); a.read()
    cells=np.stack(np.meshgrid(np.arange(0,25),np.arange(0,25),[0]),-1).reshape(-1,3).astype(np.int32)
    c.color.erase_cells(cells,.05,100)
    v._status=lambda now: 1/0
    v.update(now+1); del v._status
    now=flush(v,now+2); floor(c,5,6,scan=9); flush(v,now+2); a.read(); print("B failed update with deletion: client",len(a.points(.4)),"map",len(c.color)); v.close()
def t_ghost():
    c,v=fresh(); a=Mirror(v); floor(c,0,2); now=flush(v,0.); a.read()
    T=np.eye(4);T[0,3]=5; c.color.reanchor([T]); v.update(now+1); 
    T[0,3]=-3; c.color.reanchor([T]); v.update(now+1.1)
    for k in range(100): v.update(now+1.2+k*.1)
    a.read(); print("C two deletions within 0.5 s, then no map change: client",len(a.points(.4)),"map",len(c.color)); v.close()
def t_traj():
    from realtime.mapping.backend import MapBackend
    b=MapBackend(); tr=live.Trajectory(); x=np.zeros(3); 
    n=6000
    for i in range(n): x=x+[.16,0,0]; tr.add(b,x.copy())
    t=time.thread_time(); 
    for i in range(20): np.array(tr.xyz,np.float32)
    dt=(time.thread_time()-t)/20*1e3
    b._T_map_odom=b._T_map_odom.copy(); b._T_map_odom[0,3]=1; t=time.thread_time(); tr.add(b,x); lc=(time.thread_time()-t)*1e3
    print(f"E trajectory {n*.16:.0f} m: array {dt:.2f} ms per message, {len(tr.xyz)*12/1e3:.0f} kB each, loop {lc:.1f} ms")
def t_close():
    import socket
    c,v=fresh(); s=socket.create_connection(("127.0.0.1",v.port)); time.sleep(.2); t=time.time(); v.close(); print("H close with an idle connection: %.1f s, thread alive"%(time.time()-t),v._thread.is_alive())
for f in (t_nan,t_del,t_ghost,t_traj,t_close):
    try: f()
    except Exception as e: print(f.__name__,"EXC",repr(e))
