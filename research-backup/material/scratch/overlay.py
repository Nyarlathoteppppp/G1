import sys,numpy as np,cv2
from realtime import _core
from realtime.sensors.grandtour import GrandTourMission
from realtime.sensors.camera_utils import camera_motion, core_camera
from realtime.benchmarks.lio_grandtour import make_config
m=GrandTourMission('/home/user/data/grandtour/2024-11-11-16-14-23'); camname=sys.argv[1]; target=int(sys.argv[2]); dt=float(sys.argv[3]) if len(sys.argv)>3 else 0.0
cam=m.camera(camname); cc=core_camera(cam); lio=_core.Lio(make_config(m,[])); imu=m.imu(); st=m.image_stamps(camname); k=0; acc=[]
for i,s in enumerate(m.scans(target-70,target+6)):
    j=np.searchsorted(imu[:,0],s.t_end+0.006); lio.add_imu_batch(imu[k:j]); k=j; r=lio.process(s.t0,s.t_end,s.xyz,s.rel_time)
    if r.just_levelled: acc=[]
    T=r.T_world_imu; acc.append((lio.last_points_imu()@T[:3,:3].T+T[:3,3]).astype(np.float32))
ts=m.group('livox_points')['timestamp'][target]; q=int(np.argmin(abs(st-ts-0.05))); 
P=np.concatenate(acc[-12:]); T_wc,w,v,age=camera_motion(lio,cam,st[q]+dt); print('img',q,'age',age,'omega',w.round(3),'vel',v.round(3))
Tc=np.linalg.inv(T_wc); pc=(P@Tc[:3,:3].T+Tc[:3,3]).astype(np.float32); uv=cc.project(pc); ok=np.isfinite(uv[:,0]); uv=uv[ok]; z=pc[ok,2]; o=np.argsort(-z); im=m.image(camname,q,cam).image.copy(); im0=im.copy()
col=cv2.applyColorMap((255*np.clip(z/12,0,1)).astype(np.uint8)[:,None],cv2.COLORMAP_JET)[:,0]
for a in o: cv2.circle(im,(int(uv[a,0]),int(uv[a,1])),3,tuple(int(c) for c in col[a]),-1)
out=np.vstack([im0,im]); cv2.imwrite('/tmp/claude-0/s/952302915169/scratchpad/overlay.jpg',cv2.resize(out,None,fx=0.6,fy=0.6,interpolation=cv2.INTER_AREA)); print(ok.sum(),len(P))
