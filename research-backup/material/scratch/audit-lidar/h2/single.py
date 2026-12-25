"""H2-A. One scan-to-map update in degenerate scenes. SYNTHETIC. Same matching/weights as original; only the prior term differs."""
import sys; B='/tmp/claude-0/s/952302915169/scratchpad/audit-lidar'; sys.path[:0]=[B,B+'/h2',B+'/sim']
import numpy as np, surfel2, raycast
from scipy.spatial.transform import Rotation
from gen import pattern
import scenes
np.set_printoptions(precision=2,suppress=True,linewidth=150)
P=pattern(); rng=np.random.default_rng(1); Rm=Rotation.from_euler('xyz',[np.pi,0.0511,0]).as_matrix()
def scan(k,R,p,boxes,sr,sa,rmax=19.0,n=20000):
    d0=P[(k*n+np.arange(n))%len(P)]; d=d0+rng.normal(0,np.radians(sa),d0.shape); d/=np.linalg.norm(d,axis=1)[:,None]; D=d@R.T
    r,_=raycast.cast(boxes,np.broadcast_to(p,D.shape).copy(),D,0.1,200.0); ok=np.isfinite(r)&(r>0.38)&(r<rmax); return d0[ok]*(r[ok]+rng.normal(0,sr,ok.sum()))[:,None]
def update(m,q,R0,t0,mode,L=None):
    D=np.diag([16.]*3+[.8]*3) if L is None else L; R,t=R0.copy(),t0.copy(); K=0
    for it in range(6):
        H,b,mm,g,_,_=m.linearize(q,R,t,0.25 if it<2 else 0.194,(0.047,0.031,0.022)[min(it,2)]); 
        if mode=='map': b=b-D@np.r_[Rotation.from_matrix(R@R0.T).as_rotvec(),t-t0]
        s=np.linalg.solve(H+D+1e-8*np.eye(6),b); R=Rotation.from_rotvec(s[:3]).as_matrix()@R; t=t+s[3:]; K+=1
        if np.linalg.norm(s[:3])<0.00015 and np.linalg.norm(s[3:])<0.0004: break
    return R,t,K,H
def case(name,boxes,h,sr,sa,trials=120,nmap=40,axis='x'):
    m=surfel2.Map(0.18)
    for k in range(nmap):
        p=np.array([rng.uniform(-1.5,1.5),rng.uniform(-.1,.1),h]); R=Rotation.from_euler('z',rng.uniform(-.1,.1)).as_matrix()@Rm; q=scan(k,R,p,boxes,sr,sa); q=q[rng.choice(len(q),min(2600,len(q)),False)]; m.add(q@R.T+p)
    Lam=np.diag([(0.02/0.001)**2]*3+[(0.02/0.005)**2]*3)
    res={'orig':[], 'map_same_lambda':[], 'map_imu':[]}; ks=[]; Hs=[]
    for i in range(trials):
        p=np.array([rng.uniform(-1,1),0,h]); R=Rm; q=scan(100+i,R,p,boxes,sr,sa); q=q[rng.choice(len(q),min(2600,len(q)),False)]
        for nm,md,L in (('orig','damp',None),('map_same_lambda','map',None),('map_imu','map',Lam)):
            RR,tt,K,H=update(m,q,R,p,md,L); res[nm].append(np.r_[1e3*(tt-p),1e3*Rotation.from_matrix(RR@R.T).as_rotvec()]); 
            if nm=='orig': ks.append(K); Hs.append(H)
    H=np.mean(Hs,0); print(f'== {name}  sigma_r={sr} m, n={len(q)}, mean iterations {np.mean(ks):.1f}')
    w=np.diag(H); print('   H diag (rot xyz | trans xyz):',w[:3],'|',w[3:],'   damping 16 | 0.8')
    for nm,v in res.items():
        v=np.array(v); print(f'   {nm:16s} update from an EXACT prediction, std mm x,y,z = {v[:,:3].std(0)}   mrad roll,pitch,yaw = {v[:,3:].std(0)}   |mean| {np.abs(v.mean(0))}')
cor=scenes.corridor(False,L=(-80,80)); flo=np.array([scenes.box(-80,80,-80,80,-.5,0)])
for sr in (0.02,0.008): case('infinite corridor 2.4 x 2.7 m',cor,1.24,sr,0.1 if sr>.01 else .05)
for sr in (0.02,0.008): case('floor only (open hall)',flo,1.24,sr,0.1 if sr>.01 else .05)
