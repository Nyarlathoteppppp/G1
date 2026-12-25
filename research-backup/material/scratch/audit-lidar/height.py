import sys; sys.path.insert(0, sys.argv[1]); sys.path.insert(0, sys.argv[1]+'/lidar')
import numpy as np
from capture import Flight
f=Flight(sys.argv[2], float(sys.argv[3]), 0.0)
print({k:v for k,v in f.info.items()})
rng=np.random.default_rng(0)
def floor(i, R):
    x=f.frame(i)['xyz'].astype(float); r=np.linalg.norm(x,axis=1); p=x[(r<4)]
    up=R[2]; h=-(p@up)   # depth below sensor
    c=p[h>0.4]
    best=0
    for _ in range(500):
        A,B,D=c[rng.choice(len(c),3,replace=False)]; n=np.cross(B-A,D-A); n/=np.linalg.norm(n)+1e-12
        if n@up<0: n=-n
        if n@up<0.9: continue
        d=-(A@n); s=np.abs(c@n+d)<0.03
        if s.sum()>best: best=s.sum(); keep=s
    q=c[keep]; m=q.mean(0); n=np.linalg.eigh(np.cov(q.T))[1][:,0]; n=n if n@up>0 else -n
    return -(m@n), np.degrees(np.arccos(min(1,n@up/np.linalg.norm(up)))), best, len(c), np.std((q-m)@n)
for i in [0,5,10,20,30]: print(i, floor(i,f.first_R))
n=len(f.ts); 
for i in [n-1,n-10,n-50,n-100]: print(i, floor(i,f.first_R))
