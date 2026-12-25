"""How much of H along the corridor is normal-noise pseudo-information? compare H, predicted bias B, and H with noise-free normals. SYNTHETIC"""
import sys; B='/tmp/claude-0/s/952302915169/scratchpad/audit-lidar'; sys.path[:0]=[B,B+'/h2',B+'/sim']
import numpy as np, surfel3, raycast, scenes
from gen import pattern
from scipy.spatial.transform import Rotation
np.set_printoptions(precision=3,suppress=True,linewidth=150)
P=pattern(); rng=np.random.default_rng(1); Rm=Rotation.from_euler('xyz',[np.pi,0.0511,0]).as_matrix()
def scan(k,R,p,boxes,sr,sa,rmax=19.0,n=20000):
    d0=P[(k*n+np.arange(n))%len(P)]; d=d0+rng.normal(0,np.radians(sa),d0.shape); d/=np.linalg.norm(d,axis=1)[:,None]; D=d@R.T
    r,_=raycast.cast(boxes,np.broadcast_to(p,D.shape).copy(),D,0.1,200.0); ok=np.isfinite(r)&(r>0.38)&(r<rmax); return d0[ok]*(r[ok]+rng.normal(0,sr,ok.sum()))[:,None]
for name,bx in (('no features',scenes.corridor(False,L=(-80,80))),('door recesses',scenes.corridor(True,L=(-80,80)))):
    for sr,sa in ((0.02,.1),(0.008,.05)):
        m=surfel3.Map(0.18); 
        for k in range(40):
            p=np.array([rng.uniform(-1.5,1.5),rng.uniform(-.1,.1),1.24]); R=Rotation.from_euler('z',rng.uniform(-.1,.1)).as_matrix()@Rm; q=scan(k,R,p,bx,sr,sa); q=q[rng.choice(len(q),2600,False)]; m.add(q@R.T+p)
        h=[];b=[]
        for i in range(20):
            p=np.array([rng.uniform(-1,1),0,1.24]); q=scan(100+i,Rm,p,bx,sr,sa); q=q[rng.choice(len(q),2600,False)]; H,bv,mm,g,e,ws,BB,bb=m.linearize_deb(q,Rm,p,.194,.022); h.append(H[3,3]); b.append(BB[3,3])
        print(f'{name:14s} sigma_r {sr}: H_xx = {np.mean(h):.2f}  predicted noise part B_xx = {np.mean(b):.2f}  -> remaining (true) {np.mean(h)-np.mean(b):.2f}   (H_yy {H[4,4]:.0f})')
