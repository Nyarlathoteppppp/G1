import numpy as np,time
from realtime.visualization import live
from realtime.visualization import protocol as pr
r=np.random.default_rng(0)
ijk=np.unique(r.integers(-160,160,(110000,3)),axis=0)
k=((ijk[:,0]+(1<<20)).astype(np.uint64)<<np.uint64(42))|((ijk[:,1]+(1<<20)).astype(np.uint64)<<np.uint64(21))|(ijk[:,2]+(1<<20)).astype(np.uint64)
r.shuffle(k)
t=live.BlockTable(.4)
def T(n,f,m=30):
    a=[]
    for _ in range(m):
        s=time.thread_time();f();a.append((time.thread_time()-s)*1e3)
    print(n,np.percentile(a,[50,95]).round(3))
T('touch new',lambda:t.touch(k,0.),1)
T('touch all known',lambda:t.touch(k,1.))
T('touch 1500',lambda:t.touch(k[:1500],1.))
T('select all dirty',lambda:t.select(np.zeros(3),2.,1024))
i=np.arange(len(t));t.extracted(i,2.);t.touch(k[:1500],3.)
T('select 1500 dirty',lambda:t.select(np.zeros(3),4.,1024))
T('pending',lambda:t.pending)
T('retain',lambda:t.retain(k[1:] if 0 else k))
