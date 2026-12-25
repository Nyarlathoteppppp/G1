import sys,numpy as np
from realtime import _core
from realtime.sensors.grandtour import GrandTourMission
from realtime.sensors.camera_utils import camera_motion, core_camera
from realtime.benchmarks.fusion_ablation import prepare, select, build
from realtime.benchmarks.fusion_grandtour import to_srgb, psnr
p=prepare(GrandTourMission('/home/user/data/grandtour/2024-11-11-16-14-23'),sys.argv[1],0,260,0.5)
cfg=_core.ColorMapConfig(); cfg.voxel=0.04
f=select(p,'uniform',0.5,8); m,st=build(p,cfg,f)
print('gain G per fused frame', np.array([s.gain[1] for s in st]).round(2)[::3])
print('gain samples', np.array([s.gain_samples for s in st])[::5], 'resid', np.array([s.residual_median for s in st]).round(3)[::5])
cc=core_camera(p.cam)
print("shading", m.photometry(0)[1].round(3), "corner", round(float(np.exp(m.photometry(0)[1].sum())),3))
for i in range(0,len(p.stamps),16):
    T,w,v,_=camera_motion(p.lio,p.cam,float(p.stamps[i])); s0,s=m.evaluate(p.images[i],cc,T,w,v,0.0,0.0); s=s[s[:,10]>=2]
    if len(s)<300: continue
    a,b=to_srgb(s[:,3:6]),to_srgb(s[:,6:9]); e=((a-b)**2).mean(1); lum=b.mean(1)
    # best global affine (gain on linear) and gamma
    lo=np.log(np.clip(s[:,7],2e-3,None)); lm=np.log(np.clip(s[:,4],2e-3,None)); A=np.column_stack([lm,np.ones_like(lm)]); g=np.linalg.lstsq(A,lo,rcond=None)[0]
    print(i,'n',len(s),'gain',np.round(s0.gain,2),'psnr',round(psnr(e.mean()),2),'dark/mid/bright psnr',[round(psnr(e[(lum>=lo_)&(lum<hi)].mean()),1) if ((lum>=lo_)&(lum<hi)).sum()>30 else None for lo_,hi in ((0,.15),(.15,.4),(.4,.8),(.8,1.01))],'share',[(round(float(((lum>=lo_)&(lum<hi)).mean()),2)) for lo_,hi in ((0,.15),(.15,.4),(.4,.8),(.8,1.01))],'loglog slope',g.round(2),'mean img',round(float(p.images[i].mean()),1), 'corr', round(float(np.corrcoef(a.mean(1),b.mean(1))[0,1]),3))
