"""Delay of poses over a slow link: python slow.py bytes_per_s [orig]"""
import sys,time,threading,socket,json,subprocess
import numpy as np
if len(sys.argv)>1 and sys.argv[1]=="client":
    import struct
    from websockets.sync.client import connect
    from realtime.visualization import protocol as pr
    d=[];kinds={};t0=time.monotonic()
    with connect(f"ws://127.0.0.1:{sys.argv[2]}/ws",max_size=None,compression=None) as ws:
        while time.monotonic()-t0<float(sys.argv[3]):
            try:m=ws.recv(timeout=.5)
            except TimeoutError: continue
            k,s,t=pr.parse_header(m); ws.send(m[4:8]); kinds[k.name]=kinds.get(k.name,0)+len(m)
            if k is pr.Type.POSE: d.append((time.monotonic()-t0,time.monotonic()-t))
    a=np.array(d); print("pose delay s: n",len(a),"p50 %.2f p95 %.2f max %.2f"%tuple(np.percentile(a[:,1],[50,95,100])),"last 10 s max %.2f"%a[a[:,0]>float(sys.argv[3])-10,1].max(),kinds); sys.exit()
rate=float(sys.argv[1])
from realtime.runtime.core import RealtimeCore
from realtime.visualization import live, protocol as pr
from realtime.visualization.protocol import Type
def pipe(a,b,r):
    try:
        while (x:=a.recv(4096)): b.sendall(x); r and time.sleep(len(x)/r)
    except OSError: pass
def proxy(port):
    s=socket.socket(); s.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,16384); s.bind(("127.0.0.1",0)); s.listen()
    def run():
        while 1:
            c,_=s.accept(); u=socket.socket(); u.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,16384); u.connect(("127.0.0.1",port))
            threading.Thread(target=pipe,args=(c,u,0),daemon=True).start(); threading.Thread(target=pipe,args=(u,c,rate),daemon=True).start()
    threading.Thread(target=run,daemon=True).start(); return s.getsockname()[1]
core=RealtimeCore(); v=live.LiveView(core,port=0,min_hits=1); rng=np.random.default_rng(0)
g=np.stack(np.meshgrid(np.arange(-20,20,.05)+.02,np.arange(-10,10,.05)+.02),-1).reshape(-1,2)
core.color.insert(np.column_stack([g,0*g[:,0]+.02]).astype(np.float32),0,1)
# a pose without odometry: only the stamp matters here
U=v._robot
def upd(now,dl,out):
    out[Type.POSE]=(now,np.eye(4),np.zeros(3),0.02)+(time.monotonic(),)
v._robot=upd
p=proxy(v.port); T=40
c=subprocess.Popen([sys.executable,"-I",__file__,"client",str(p),str(T)]); k=0
while c.poll() is None:
    k+=1; v.update(time.monotonic()); time.sleep(.1)
    if k%5==0:
        x=k*.01; q=g[(np.abs(g-[x,0])<6).all(1)]; core.color.insert(np.column_stack([q,0*q[:,0]+.02+rng.uniform(0,.02)]).astype(np.float32),0,k)
v.close()
