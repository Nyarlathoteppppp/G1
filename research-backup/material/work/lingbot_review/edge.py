"""Synthetic scene: does patch_depth ever pick a surface the camera cannot see?"""
import numpy as np, time
from realtime import _core
from realtime.geometry import make, rot, transform, inv
from realtime.semantic_memory.depth import *
R=np.array([[0,0,1.],[-1,0,0],[0,-1,0]])
rng=np.random.default_rng(0)
def scene():
    b=[([-12,-12,-.1],[12,12,0]),([9,-12,0],[9.2,12,4])]
    for _ in range(14):
        x,y=rng.uniform(1.5,8),rng.uniform(-4,4); w=rng.choice([.04,.08,.3,.8]); h=rng.uniform(.4,2)
        b.append(([x-w/2,y-w/2,0],[x+w/2,y+w/2,h]))
    return [(np.array(a,float),np.array(c,float)) for a,c in b]
def cast(o,d,boxes):
    t=np.full(len(d),np.inf)
    with np.errstate(divide='ignore',invalid='ignore'):
        for lo,hi in boxes:
            a,b=(lo-o)/d,(hi-o)/d
            n,f=np.nanmax(np.minimum(a,b),1),np.nanmin(np.maximum(a,b),1)
            h=(n<=f)&(n>1e-3); t=np.where(h,np.minimum(t,n),t)
    return t
tot=dict(valid=0,leak=0,centre_diff=0,minor=0); leaks=[]
for s in range(12):
    boxes=scene(); cam=np.array([0.05,0,1.15]); lid=np.array([0,0.0,1.25+0.15*(s%2)])
    pts=[]
    for k in range(20):
        n=20000; az=rng.uniform(-np.pi,np.pi,n); sz=np.sin(rng.uniform(np.deg2rad(-52),np.deg2rad(7),n)); c=np.sqrt(1-sz**2)
        d=np.column_stack([c*np.cos(az),c*np.sin(az),sz]); t=cast(lid,d,boxes); ok=t<15
        p=(lid+d*t[:,None])[ok]+rng.normal(0,.01,(ok.sum(),3)); pts.append(_core.voxel_filter(p.astype(np.float32),.04))
    pts=np.concatenate(pts)
    K=np.array([[320.,0,319.5],[0,320.,239.5],[0,0,1]]); T=make(rot('y',.2*(s%3))@R,cam)
    v=View(np.zeros((480,640,3),np.uint8),K,T,np.ones((15,20),bool),32)
    d=patch_depth(pts,v)
    u,w=np.meshgrid(np.arange(640),np.arange(480)); rays=np.stack([(u-K[0,2])/320,(w-K[1,2])/320,np.ones_like(u,float)],-1).reshape(-1,3)
    z=cast(cam,rays@T[:3,:3].T,boxes).reshape(480,640)
    for r,c in np.argwhere(d.valid):
        q=transform(inv(T),d.points[r,c][None].astype(float))[0]; uu,vv=int(round(320*q[0]/q[2]+319.5)),int(round(320*q[1]/q[2]+239.5))
        near=z[max(0,vv-3):vv+4,max(0,uu-3):uu+4]; tol=.12+.04*q[2]
        tot['valid']+=1
        if q[2]>near.max()+tol+.05: tot['leak']+=1; leaks.append((s,r,c,round(q[2],2),round(near.max(),2)))
        if abs(q[2]-z[r*32+16,c*32+16])>.15+.05*q[2]: tot['centre_diff']+=1
        P=z[r*32:r*32+32,c*32:c*32+32]; share=(np.abs(P-q[2])<.15+.05*q[2]).mean()
        tot['minor']+=share<.3
print(tot,leaks[:20])
