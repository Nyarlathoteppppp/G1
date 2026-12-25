import numpy as np,time,cv2,sys
from realtime import _core
from realtime.sensors.grandtour import GrandTourMission
from realtime.benchmarks.lio_grandtour import make_config
m=GrandTourMission('/home/user/data/grandtour/2024-11-11-16-14-23'); lio=_core.Lio(make_config(m,[])); imu=m.imu(); k=0
cfg=_core.LocalMapConfig(); cfg.robot_height=1.0; lm=None; st=[]; N=int(sys.argv[1]); snaps=[]
for i,s in enumerate(m.scans(0,N)):
    j=np.searchsorted(imu[:,0],s.t_end+0.006); lio.add_imu_batch(imu[k:j]); k=j; r=lio.process(s.t0,s.t_end,s.xyz,s.rel_time)
    if not r.levelled: continue
    T=r.T_world_imu; P=(lio.last_points_imu()@T[:3,:3].T+T[:3,3]).astype(np.float32); O=T[:3,3]
    if lm is None:
        g=P[(np.linalg.norm(P[:,:2]-O[:2],axis=1)<3)]; h=np.histogram(g[:,2],bins=np.arange(-2,1,0.02)); zf=h[1][np.argmax(h[0])]+0.01; print('ground z',zf); lm=_core.LocalMap(cfg); lm.assume_free(O[0],O[1],0.9,zf); base=zf-O[2]
    foot=np.array([O[0],O[1],O[2]+base]); q=lm.update(r.t,P,O,foot); st.append([q.ms_total,q.ms_rays,q.ms_update,q.ms_ground,q.ms_esdf,q.ms_tracks,q.dynamic_points,q.tracks,q.voxels_touched,q.cleared])
    if i in (N//2,N-1): snaps.append((lm.state.copy(),lm.esdf.copy(),lm.ground.copy(),lm.grid_origin.copy(),O.copy()))
st=np.array(st); print('ms total/rays/update/ground/esdf/tracks p50',np.median(st[:,:6],0).round(2),'p95',np.percentile(st[:,:6],95,axis=0).round(2)); print('dyn pts p50/p95',np.percentile(st[:,6],[50,95]),'tracks max',st[:,7].max(),'touched',np.median(st[:,8]),'cleared',np.median(st[:,9]))
ims=[]
for state,esdf,gr,org,O in snaps:
    pal=np.array([[60,60,60],[200,230,200],[40,40,220],[0,160,255]],np.uint8); im=pal[state]; c=((O[:2]-org)/cfg.cell).astype(int); im=im.copy(); cv2.circle(im,(int(c[0]),int(c[1])),2,(255,0,0),-1); e=(np.clip(esdf/2,0,1)*255).astype(np.uint8); ims.append(np.hstack([im,cv2.applyColorMap(e,cv2.COLORMAP_VIRIDIS)])[::-1]); print({n:int((state==i).sum()) for i,n in enumerate(['unk','free','obs','drop'])}, 'ground p5/50/95',np.nanpercentile(gr[state==1],[5,50,95]).round(3))
cv2.imwrite('/tmp/claude-0/s/952302915169/scratchpad/lm.png',cv2.resize(np.vstack(ims),None,fx=3,fy=3,interpolation=cv2.INTER_NEAREST))
