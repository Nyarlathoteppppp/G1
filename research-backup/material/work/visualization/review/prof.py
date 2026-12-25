import sys,time,json,os
import numpy as np
from realtime.visualization import live,demo
V=live.LiveView; T=time.thread_time; rec=[]
O=V.update; cur={}
def wrap(cls,name,key):
    f=getattr(cls,name)
    def g(self,*a):
        t=T(); r=f(self,*a); cur[key]=cur.get(key,0)+(T()-t)*1e3; return r
    setattr(cls,name,g)
for c,n in ((V,"_robot"),(V,"_map"),(V,"_state"),(live.BlockTable,"touch"),(live.BlockTable,"select"),(live.BlockTable,"retain")): wrap(c,n,n)
E=live.BlockTable.extracted
def ex(self,i,now): cur["n"]=len(i); E(self,i,now)
live.BlockTable.extracted=ex
def up(self,now):
    cur.clear(); t=T(); w=time.perf_counter(); O(self,now); cur.update(all=(T()-t)*1e3,wall=(time.perf_counter()-w)*1e3,backlog=self.table.backlog,blocks=len(self.table),dirty=self.table.pending); rec.append(dict(cur))
V.update=up
fin=demo.finish
def finish(v,t,h):
    n=len(rec)
    for k in ("all","wall","_robot","touch","select","retain","_map","_state","n","backlog","blocks","dirty"):
        a=np.array([r.get(k,0) for r in rec]); print(f"{k:8s} p50 {np.percentile(a,50):8.2f} p95 {np.percentile(a,95):8.2f} max {a.max():8.2f}  last {np.mean(a[-20:]):8.1f}")
    t=v.table; d=np.linalg.norm(t.center-v._position,axis=1); new=t.count==0; late=np.isfinite(t.dirty)
    print("never sent",int(new.sum()),"nearest never sent %.1f m"%(d[new].min() if new.any() else -1))
    for a,b in ((0,5),(5,10),(10,20),(20,99)):
        m=(d>=a)&(d<b); w=(rec and v._now)-t.dirty[m&late]; print(f"{a}-{b} m: blocks {m.sum()} waiting {(m&late).sum()} oldest change waits p50 {np.median(w) if len(w) else 0:.1f} s max {w.max() if len(w) else 0:.1f} s")
    print("load",os.getloadavg()[0]); v.close(); sys.exit()
demo.finish=finish
demo.main()
