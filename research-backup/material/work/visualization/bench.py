"""python -I bench.py big | gil | replay-<sim|gt>"""
import sys,time,os,json,threading,struct
import numpy as np
from realtime.visualization import live, demo
from realtime.runtime.core import RealtimeCore
def pct(a): a=np.asarray(a);return dict(n=len(a),p50=round(float(np.percentile(a,50)),2),p95=round(float(np.percentile(a,95)),2),p99=round(float(np.percentile(a,99)),2),max=round(float(a.max()),2))
wall,cpu=[],[]
U=live.LiveView.update
def timed(self,now):
    a,b=time.perf_counter(),time.thread_time();U(self,now);wall.append((time.perf_counter()-a)*1e3);cpu.append((time.thread_time()-b)*1e3)
live.LiveView.update=timed
def client(port,stop,ack=True):
    from websockets.sync.client import connect
    import socket
    for _ in range(600):              # on a busy computer the server needs a while
        try: socket.create_connection(("127.0.0.1",port),1).close(); break
        except OSError: time.sleep(.2)
    with connect(f"ws://127.0.0.1:{port}/ws",max_size=None,compression=None) as ws:
        while not stop.is_set():
            try:m=ws.recv(timeout=.2)
            except TimeoutError:continue
            if ack:ws.send(m[4:8])
def report(tag,**k):print(tag,json.dumps(dict(wall_ms=pct(wall),cpu_ms=pct(cpu),load=[round(x,1) for x in os.getloadavg()],**k)),flush=True);wall.clear();cpu.clear()
what=sys.argv[1]
if what=="big":
    core=RealtimeCore();rng=np.random.default_rng(0)
    def pts(n,r):
        return np.column_stack([rng.uniform(-r,r,n),rng.uniform(-r,r,n),rng.integers(0,3,n)*2.7+rng.normal(0,.01,n)]).astype(np.float32)
    for k in range(60):
        p=pts(150000,33);core.color.insert(p,(np.abs(p[:1,0])>0).astype(int)[0],k)
    v=live.LiveView(core,port=0,min_hits=1);now=0.;s=0
    print("voxels",len(core.color),"blocks",core.color.blocks)
    v.update(now);now+=.1;s+=1
    while v.table.pending: v.update(now);now+=.1;s+=1
    time.sleep(1);report("fill",updates=s,store=v.stats()["store_mb"])
    for k in range(200):
        core.color.insert(pts(20000,8),0,100+k);v.update(now);now+=.1;time.sleep(.09)
    report("steady: scan of 20000 points in 16x16 m",skipped=v.skipped)
    while v.table.pending: v.update(now);now+=1.
    wall.clear();cpu.clear()
    T=np.eye(4);T[0,3]=.7;core.color.reanchor([T]*2);s=0;t0=now
    v.update(now);print("first after loop",wall,cpu)
    v.update(now);now+=.1;s+=1
    while v.table.pending: v.update(now);now+=.1;s+=1
    report("loop closure",sim_seconds_to_converge=round(now-t0,1));v.close()
elif what=="gil":
    core=RealtimeCore();rng=np.random.default_rng(0)
    for mode in ("off","on, no client","on, 1 client","on, 3 clients"):
        core.color=type(core.color)(core.color.config)
        v=None if mode=="off" else live.LiveView(core,port=0,min_hits=1);stop=threading.Event();lat=[]
        import subprocess
        cl=[subprocess.Popen([sys.executable,"-I",__file__,"client",str(v.port)]) for _ in range({"on, 1 client":1,"on, 3 clients":3}.get(mode,0))]
        time.sleep(1.5)
        def guard():
            x=np.ones(3)
            while not stop.is_set():
                time.sleep(.005);t=time.perf_counter()
                for _ in range(100): x=np.clip(x*1.,0,1)
                lat.append((time.perf_counter()-t)*1e3)
        th=threading.Thread(target=guard);th.start()
        for k in range(250):
            t=time.perf_counter();c=rng.uniform(-20,20,2)
            p=np.column_stack([rng.uniform(-6,6,20000)+k*.05,rng.uniform(-6,6,20000),rng.normal(0,.01,20000)]).astype(np.float32)
            core.color.insert(p,0,k)
            if v:v.update(k*.1)
            time.sleep(max(0,.05-(time.perf_counter()-t)))
        stop.set();th.join();print(mode,"guard-like job ms",pct(lat),"load",os.getloadavg()[0],flush=True)
        for c in cl:c.kill()
        if v:v.close()
elif what=="client":client(int(sys.argv[2]),threading.Event())
else:
    sys.argv=["demo"]+sys.argv[2:]
    import threading as th
    port=int(sys.argv[sys.argv.index("--port")+1])
    def later():
                import subprocess;global c;c=subprocess.Popen([sys.executable,"-I",__file__,"client",str(port)])
    c=None;th.Thread(target=later,daemon=True).start();demo.main();c and c.kill();report("replay")
