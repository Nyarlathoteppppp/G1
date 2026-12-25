import numpy as np
z=np.load('/tmp/claude-0/s/952302915169/scratchpad/show/close.npz'); print({k:z[k].shape for k in z.files})
from sys import path; path.insert(0,'/home/user/G1')
xyz,views,hits=z['xyz'],z['views'],z['hits']; T=z['held_T'][int(np.flatnonzero(z['held_k']==440)[0])]
from realtime.sensors.grandtour import GrandTourMission
from realtime.sensors.camera_utils import core_camera, scaled
m=GrandTourMission('/home/user/data/grandtour/2024-11-11-16-14-23'); cam=scaled(m.camera('hdr_front'),0.3); core=core_camera(cam); W,H=cam.width,cam.height
p=(xyz-T[:3,3])@T[:3,:3]; near=(np.linalg.norm(p,axis=1)<25)&(p[:,2]>0.3)
q=np.asarray(core.project(xyz[near]))[:,:2] if False else np.asarray(core.project(p[near].astype(np.float64)))[:,:2]
d=p[near][:,2]; v=views[near]; h=hits[near]
def zbuf(sel):
    b=np.full((H,W),np.inf); vb=np.full((H,W),-1)
    u=np.floor(q[sel]).astype(int); ok=(u[:,0]>=1)&(u[:,0]<W-1)&(u[:,1]>=1)&(u[:,1]<H-1); u=u[ok]; dd=d[sel][ok]; vv=v[sel][ok]; o=np.argsort(-dd)
    for dx in (-1,0,1):
        for dy in (-1,0,1):
            x,y=u[o,0]+dx,u[o,1]+dy; t=np.full((H,W),np.inf); t[y,x]=dd[o]; tv=np.full((H,W),-1); tv[y,x]=vv[o]; k=t<b; b[k]=t[k]; vb[k]=tv[k]
    return b,vb
b,vb=zbuf(h>=2); y0,y1=int(0.225*H),int(0.975*H); a=vb[y0:y1]; print('image',W,H,'crop rows',y0,y1)
print('pixels with a surface %.1f%%, of these the nearest voxel has no colour: %.1f%%'%((a>=0).mean()*100,(a==0).sum()/max((a>=0).sum(),1)*100))
from PIL import Image
ph=np.asarray(Image.open('/home/user/data/grandtour/2024-11-11-16-14-23/img/hdr_front/000440.jpeg').convert('RGB').resize((W,H))).copy()
o=ph.copy(); o[vb==0]=(255,0,255); o[vb<0]=(o[vb<0]*0.4).astype(np.uint8)
s=np.concatenate([ph[y0:y1],o[y0:y1]],1); Image.fromarray(s).resize((s.shape[1]*2,s.shape[0]*2)).save('/tmp/claude-0/s/952302915169/scratchpad/pub_review/pictures/hidden.png'); print(s.shape)
