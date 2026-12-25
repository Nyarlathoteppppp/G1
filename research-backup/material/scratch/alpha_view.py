import sys,numpy as np,cv2
from realtime import _core
from realtime.sensors.grandtour import GrandTourMission
from realtime.sensors.camera_utils import camera_motion, core_camera
from realtime.benchmarks.fusion_ablation import prepare, select, build
from realtime.benchmarks.fusion_grandtour import to_srgb, psnr
from realtime.visualization.render import splat, linear_to_srgb8
p=prepare(GrandTourMission('/home/user/data/grandtour/2024-11-11-16-14-23'),sys.argv[1],0,int(sys.argv[2]),0.5)
cfg=_core.ColorMapConfig(); cfg.voxel=0.04
f=select(p,'uniform',0.5,8); m,st=build(p,cfg,f); cc=core_camera(p.cam); ims=[]
for i in [int(x) for x in sys.argv[3].split(',')]:
    T,w,v,_=camera_motion(p.lio,p.cam,float(p.stamps[i])); s0,s=m.evaluate(p.images[i],cc,T,w,v,0.0,0.0); s=s[s[:,10]>=2]
    H,W=p.cam.height,p.cam.width; size=cfg.voxel*p.cam.K[0,0]/s[:,2]*1.2
    pred,_=splat(s[:,:2],s[:,2],linear_to_srgb8(s[:,3:6])[:,::-1],size,(H,W)); obs,_=splat(s[:,:2],s[:,2],linear_to_srgb8(s[:,6:9])[:,::-1],size,(H,W))
    e=np.abs(to_srgb(s[:,3:6])-to_srgb(s[:,6:9])).mean(1); err,_=splat(s[:,:2],s[:,2],cv2.applyColorMap((np.clip(e*2.5,0,1)*255).astype(np.uint8)[:,None],cv2.COLORMAP_INFERNO)[:,0],size,(H,W))
    ims.append(np.vstack([p.images[i],obs,pred,err]))
cv2.imwrite('/tmp/claude-0/s/952302915169/scratchpad/alpha_view.jpg',cv2.resize(np.hstack(ims),None,fx=0.75,fy=0.75,interpolation=cv2.INTER_AREA))
