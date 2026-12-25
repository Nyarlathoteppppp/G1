import sys; sys.path.insert(0,'/home/user/work/lio_dev')
import numpy as np
from realtime.config import g1
from realtime.localization.leg_odometry import LegConfig,LegOdometry
from realtime.sensors.bag import BagReplay
O='/tmp/claude-0/s/952302915169/scratchpad/'; off=0.0087
bag,ref=sys.argv[1],sys.argv[2]
d=np.load(O+ref); T,R=d['T'],d['R']; t=R[:,0]; bias=R[:,21:24]
up=np.asarray(g1.core_config().lio.T_body_imu)[:3,:3]
lo=LegOdometry(LegConfig()); gyro=np.zeros(3); k=0; out=[]
i=0
for e in BagReplay(bag,topics={"/livox/imu":"imu","/g1/joint_state":"joints"}).events(("imu","joints")):
    if e.kind=='imu':
        gyro=e.data[1:4]
        while i<len(t) and e.data[0]>=t[i]:
            g=lo.velocity(t[i])
            out.append((i,*(g[1] if g is not None else (np.nan,)*3),g[2] if g is not None else np.nan)); i+=1
    else:
        k+=1
        if k%4==0:
            j=max(0,min(i,len(t)-1)); lo.push(e.data.t,e.data.position.reshape(2,3)@up,e.data.velocity.reshape(2,3)@up,gyro-bias[j],T[j,2,:3])
L=np.array(out); idx=L[:,0].astype(int); vl=np.einsum('nij,nj->ni',T[idx,:3,:3],L[:,1:4]); p=T[idx,:3,3]; tt=t[idx]
v=np.gradient(p,tt,axis=0); np.savez(O+'legs_'+ref,t=tt,vl=vl,v=v,sigma=L[:,4],p=p)
ok=np.isfinite(vl[:,0]); print('scans',len(tt),'with legs',ok.mean().round(3),'sigma p50',np.nanmedian(L[:,4]).round(3))
hv=np.linalg.norm(v[:,:2],axis=1)
for w in (100,):
    rows=[]
    for a in range(60,len(tt)-w,w):
        s=slice(a,a+w); m=ok[s]; dt=np.diff(tt[a:a+w+1])
        ds=(v[s]*dt[:,None])[m].sum(0); dl=(vl[s]*dt[:,None])[m].sum(0)
        dist=np.linalg.norm(ds[:2])
        if dist>3: u=ds[:2]/dist; rows.append((tt[a]-tt[0],dist,dl[:2]@u/dist,(dl[:2]@np.array([-u[1],u[0]]))/dist,(dl[2]-ds[2])/dist,m.mean()))
    r=np.array(rows); print('10 s windows with >3 m:',len(r),'scale p5 p50 p95',np.percentile(r[:,2],[5,50,95]).round(3),'side p5 p50 p95',np.percentile(r[:,3],[5,50,95]).round(3),'up',np.percentile(r[:,4],[5,50,95]).round(3))
    for q in r[:: max(1,len(r)//25)]: print(q.round(3))
