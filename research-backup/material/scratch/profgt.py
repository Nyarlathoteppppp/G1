# profgt.py ROOT mission "k=v ..." : which directions are weak outdoors, and what the profile test says about them
import sys; root=sys.argv[1]; sys.path.insert(0,root)
import numpy as np
np.set_printoptions(precision=3,suppress=True,linewidth=180)
from realtime import _core
from realtime.benchmarks.lio_grandtour import make_config
from realtime.sensors.grandtour import GrandTourMission
m=GrandTourMission('/home/user/data/grandtour/'+sys.argv[2]); cfg=make_config(m,sys.argv[3].split())
lio=_core.Lio(cfg); imu=m.imu(); k=0; rows=[]; T=[]
for i,scan in enumerate(m.scans(0,None)):
    j=np.searchsorted(imu[:,0],scan.t_end+cfg.lidar_time_offset+0.006); lio.add_imu_batch(imu[k:j]); k=j
    r=lio.process(scan.t0,scan.t_end,scan.xyz,scan.rel_time); T.append(np.asarray(r.T_world_imu))
    P=np.asarray(lio.covariance)
    for q in np.asarray(r.profile): rows.append([i,*q])
R=np.array(rows); T=np.array(T); np.savez(sys.argv[4],R=R,T=T)
c=R[:,11:17]; rot=np.linalg.norm(c[:,:3],axis=1)/3; tr=np.linalg.norm(c[:,3:],axis=1)
print('profiles',len(R),'used',int(R[:,9].sum()),'share of rotation: p10 p50 p90',np.percentile(rot/(rot+tr),[10,50,90]))
Rw=np.einsum('nij,nj->ni',T[R[:,0].astype(int),:3,:3],c[:,:3])   # rotation axis in the world
print('rotation axis |z| p50',np.median(np.abs(Rw[:,2])/np.maximum(1e-9,np.linalg.norm(Rw,axis=1))),'translation |z| p50',np.median(np.abs(c[:,5])/np.maximum(1e-9,tr)))
s=np.sign(np.where(np.abs(Rw[:,2])>0.05,Rw[:,2],1)); e=R[:,5]*s
print('e (along +yaw) mean',e.mean(),'std',e.std(),'| sigma p50',np.median(R[:,6]),'prior sigma p50',np.median(R[:,10]),'| rises p10/p50',np.percentile(R[:,1:3].min(1),[10,50]),'spread p10/p50',np.percentile(R[:,3:5].min(1),[10,50]))
for a in range(0,len(T),200):
    q=(R[:,0]>=a)&(R[:,0]<a+200)
    if q.sum()>5: print(f'scans {a:5d}: profiles {q.sum():4d} used {int(R[q,9].sum()):4d} rot share {np.median((rot/(rot+tr))[q]):.2f} |axis z| {np.median(np.abs(Rw[q,2])/np.maximum(1e-9,np.linalg.norm(Rw[q],axis=1))):.2f} e mean {e[q].mean():+.4f} std {e[q].std():.4f} sigma {np.median(R[q,6]):.4f} prior {np.median(R[q,10]):.4f} move dir {np.median(np.abs(c[q,3:]),axis=0)}')
