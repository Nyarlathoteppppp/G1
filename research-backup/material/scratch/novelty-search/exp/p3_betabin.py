"""REAL public data (rope voxels, p3_beams2_*.npy / p3_robust_rope.npy; quadruped, one mission). NOT a G1.
(1) Does a beta-binomial (over-dispersed) model predict P(no hit | n crossing beams) on held-out data where the independent-beam model fails?
(2) What would a simple 'hold' rule recover? Emulated on per-scan returns within 15 cm of the rope point."""
import numpy as np
from scipy.special import betaln
from scipy.optimize import minimize
rng=np.random.default_rng(0); b=np.array([1.0,1.5,2.0,2.5,3.0,4.0])
def windows(r,win):
    out=[]
    for v in np.unique(r[:,0]):
        x=r[r[:,0]==v]; x=x[np.argsort(x[:,1])]
        for s in np.split(x,np.flatnonzero(np.diff(x[:,1])>30)+1):
            w=((s[:,1]-s[0,1])//win).astype(int)
            for k in np.unique(w): y=s[w==k]; out.append((v,y[0,1],y[:,2].mean(),y[:,3].sum(),(y[:,3]+y[:,4]).sum()))
    return np.array(out,float)
def nll(t,k,n): a,c=np.exp(t); return -(betaln(k+a,n-k+c)-betaln(a,c)).sum()
for vs in (10,5):
    W=windows(np.load(f'p3_beams2_{vs}.npy'),10); blk=((W[:,1]//200).astype(int)%2)==0; vox=np.unique(W[:,0]); hv=rng.permutation(vox)[:len(vox)//2]; sv=np.isin(W[:,0],hv)
    for lab,tr in (('time split (even/odd 20 s blocks)',blk),('voxel split',sv)):
        pi=np.zeros(len(W)); pb=np.zeros(len(W)); par=[]
        for lo,hi in zip(b[:-1],b[1:]):
            m=(W[:,2]>=lo)&(W[:,2]<hi); a=m&tr; k,n=W[a,3],W[a,4]; q=k.sum()/n.sum(); f=min((minimize(nll,x0,args=(k,n),method='Nelder-Mead') for x0 in ([-1.,1.],[-3.,-1.],[0.,2.])),key=lambda z:z.fun); A,C=np.exp(f.x); par.append((lo,q,A,C,1/(A+C+1)))
            pi[m]=(1-q)**W[m,4]; pb[m]=np.exp(betaln(A,C+W[m,4])-betaln(A,C))
        te=~tr&(W[:,2]>=b[0])&(W[:,2]<b[-1]); o=W[:,3]==0; print(f'== voxel {vs} cm, 1 s windows, {lab}: test windows {te.sum()}'); print('   range: q, alpha, beta, intra-window correlation rho:',[(float(x[0]),round(x[1],3),round(x[2],3),round(x[3],2),round(x[4],2)) for x in par])
        for lo,hi in ((3,6),(6,12),(12,25),(25,50),(50,9999)):
            m=te&(W[:,4]>=lo)&(W[:,4]<hi)
            if m.sum()>30: print(f'   beams {lo}-{hi-1}: n={m.sum()}, observed P(no hit) {o[m].mean():.2f} | independent {pi[m].mean():.3f} | beta-binomial {pb[m].mean():.2f}')
        for lo,hi in zip(b[:-1],b[1:]):
            m=te&(W[:,2]>=lo)&(W[:,2]<hi); print(f'   range {lo}-{hi} m: observed {o[m].mean():.2f} | independent {pi[m].mean():.3f} | beta-binomial {pb[m].mean():.2f}')
print('== hold rule (>=2 returns within the last T s keep the point an obstacle, no clearing); share of time a rope / solid point is flagged, by range')
for name in ('rope','control'):
    r=np.load(f'p3_robust_{name}.npy')
    for T in (0.4,1.0,2.0,5.0,10.0):
        res=[]
        for v in np.unique(r[:,0]):
            x=r[r[:,0]==v]; x=x[np.argsort(x[:,1])]; c=np.r_[0,np.cumsum(x[:,3])]; j=np.searchsorted(x[:,1],x[:,1]-T*10+1e-6,side='left'); res.append(np.c_[x[:,2],(c[1:]-c[j])>=2])
        res=np.concatenate(res); print(f'   {name:8s} T={T:4.1f} s:',{f'{lo}-{hi}':round(float(res[(res[:,0]>=lo)&(res[:,0]<hi),1].mean()),2) for lo,hi in zip(b[:-1],b[1:])})
