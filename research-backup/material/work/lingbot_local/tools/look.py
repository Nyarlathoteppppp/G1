import numpy as np, cv2
from realtime.benchmarks.lingbot_local import *
s=Scene("/home/user/data/grandtour/2024-11-11-16-14-23","/home/user/work/lingbot_local/scene.npz","hdr_front")
c=L.LingBotLocalConfig(); K=L.view_intrinsics(c)
# camera height: ground under the path
T=s.poses; ims=[]
hs=[]
for i in range(100,len(s.index)-100,150):
    p=T[i][:3,3]; near=s.points[np.abs(s.stamp-s.stamps[i])<4]; near=near[np.linalg.norm(near[:,:2]-p[:2],axis=1)<1.5]
    if len(near)>50: hs.append(p[2]-np.percentile(near[:,2],10))
print("camera height above ground: median %.2f"%np.median(hs), np.round(hs,2))
import time
for i in np.linspace(100,len(s.index)-100,12).astype(int):
    im=s.m.image("hdr_front",int(s.index[i]),s.cam).image; R=T[i][:3,:3]; Rv=L.view_rotation(R,False)
    a=time.perf_counter(); v,val=L.virtual_view(im,s.cam,R.T@Rv@L.R_FLU_OPTICAL,K,(640,480)); b=time.perf_counter()
    f=s.future(float(s.stamps[i]),0,4)-T[i][:3,3]; f[:,2]-=np.median(hs); q=f@Rv; q=q[q[:,0]>0.7]
    for x,y,z in q: cv2.circle(v,(int(319.5-320*y/x),int(239.5-320*z/x)),4,(0,0,255),-1)
    ims.append(cv2.resize(v,(400,300)))
print("warp ms",(b-a)*1e3,"valid",val)
cv2.imwrite("/home/user/work/lingbot_local/look.jpg",np.vstack([np.hstack(ims[k:k+4]) for k in (0,4,8)]))
