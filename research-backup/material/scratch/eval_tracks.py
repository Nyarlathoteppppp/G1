# Scores the obstacle tracker on recorded local-map inputs against the true pedestrians.
import sys; S=sys.argv[1]; sys.path.insert(0,S)
import numpy as np, glob
from realtime import _core
from realtime.config.g1 import core_config
O='/tmp/claude-0/s/952302915169/scratchpad'
opts=dict(kv.split('=') for kv in sys.argv[2].split(',')) if len(sys.argv)>2 and sys.argv[2] else {}
verbose=len(sys.argv)>3
cfg0=core_config().local_map if hasattr(core_config(),'local_map') else None
E=[];tot=dict(vis=0,found=0,false=0,falset=0,scans=0,dyn_false=0,dyn=0); delays=[]; ms=[]
for f in sorted(glob.glob(O+'/trk/*.npz')):
    d=np.load(f); off=np.concatenate([[0],np.cumsum(d['n'])])
    c=type(cfg0)()
    for k in dir(cfg0):
        if not k.startswith('_'): setattr(c,k,getattr(cfg0,k))
    for k,v in opts.items(): setattr(c,k,type(getattr(c,k))(float(v)))
    L=_core.LocalMap(c); first=True; since={}; prev={}
    for i,t in enumerate(d['t']):
        xyz=d['xyz'][off[i]:off[i+1]]; foot=d['foot'][i]; o=d['origin'][i]
        if first: L.assume_free(foot[0],foot[1],1.0,foot[2]); first=False
        st=L.update(t,xyz,o,foot); ms.append(st.ms_tracks); tot['scans']+=1
        w=d['walk'][i].copy(); w[:,:2]-=w[:,2:]*(d['now'][i]-t)     # to the time of the scan
        dyn=np.asarray(L.dynamic_index); q=xyz[dyn,:2] if len(dyn) else np.zeros((0,2))
        tr=[k for k in L.tracks if k.hits>=c.confirm_hits and k.t==t]
        near_w=np.min([np.linalg.norm(q-w[k,:2],axis=1) for k in range(len(w))],0) if len(q) else np.zeros(0)
        tot['dyn']+=len(q); tot['dyn_false']+=int((near_w>0.5).sum())
        for k in range(len(w)):
            v=np.linalg.norm(w[k,2:]); key=k
            # restart the clock when the walker starts or turns
            if v<0.1: since.pop(key,None); prev[key]=w[k,2:]; continue
            if key not in prev or np.dot(prev[key],w[k,2:])<0.7*v*v: since[key]=[t,None]
            prev[key]=w[k,2:].copy()
            r=np.linalg.norm(w[k,:2]-o[:2])
            pts=(np.linalg.norm(xyz[:,:2]-w[k,:2],axis=1)<0.30)&(xyz[:,2]>foot[2]+0.3)&(xyz[:,2]<foot[2]+1.7)
            if r>5 or pts.sum()<25: since.pop(key,None); continue
            tot['vis']+=1
            best=min(tr,key=lambda a:np.linalg.norm(a.position-w[k,:2]),default=None)
            age=t-since[key][0] if key in since else 99
            if best is None or np.linalg.norm(best.position-w[k,:2])>0.6: continue
            tot['found']+=1
            u=(w[k,:2]-o[:2])/r; e=best.position-w[k,:2]; ev=best.velocity-w[k,2:]
            sv=np.sqrt(np.trace(np.asarray(best.covariance)[2:,2:])/2)
            E.append([age,e@u,e@np.array([-u[1],u[0]]),np.linalg.norm(e),np.linalg.norm(ev),sv,best.radius,r])
            if key in since and since[key][1] is None and np.linalg.norm(ev)<0.4: since[key][1]=age; delays.append(age); (print('late',f[-9:],'t',round(float(t),2),'walker',k,'age',round(float(age),2)) if age>0.7 else None)
        for a in tr:
            if np.linalg.norm(a.velocity)>0.21 and np.min(np.linalg.norm(w[:,:2]-a.position,axis=1))>0.7:
                tot['false']+=1
                if verbose: print('false',f[-9:],round(float(t-d['t'][0]),1),'pos',np.round(a.position,2),'v',np.round(a.velocity,2),'hits',a.hits,'robot',np.round(o[:2],2),'walkers',np.round(w[:,:2],1).tolist())
E=np.array(E)
print(f"{S[-12:]} {opts} visible {tot['vis']} found {tot['found']/tot['vis']:.3f} false tracks/scan {tot['false']/tot['scans']:.3f} false dynamic points {tot['dyn_false']/max(1,tot['dyn']):.3f} ms {np.mean(ms):.2f}/{np.percentile(ms,99):.2f}")
for n,m in (('age<0.5',E[:,0]<.5),('0.5-1.0',(E[:,0]>=.5)&(E[:,0]<1)),('1-2',(E[:,0]>=1)&(E[:,0]<2)),('>2',E[:,0]>=2)):
    e=E[m]
    if len(e): print(f"  {n:8} n {len(e):4} along {e[:,1].mean():+.3f}±{e[:,1].std():.3f} across {e[:,2].mean():+.3f}±{e[:,2].std():.3f} | pos err p50 {np.median(e[:,3]):.3f} p95 {np.percentile(e[:,3],95):.3f} | vel err p50 {np.median(e[:,4]):.2f} p95 {np.percentile(e[:,4],95):.2f} | claimed sigma_v {e[:,5].mean():.2f} | radius {e[:,6].mean():.2f}")
print(f"  time until velocity is right within 0.4 m/s: n {len(delays)} p50 {np.median(delays):.2f} p95 {np.percentile(delays,95):.2f} max {np.max(delays):.2f}")
