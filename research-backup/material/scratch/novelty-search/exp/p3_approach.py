"""REAL public data (GrandTour 2024-11-11-16-14-23, quadruped, one mission). NOT a G1. Uses p3_robust_{rope,control}.npy (deskewed; return within 15 cm of the point; scans in which the point is occluded carry no hit and no pass).
Approach = the point's range goes from >=3.4 m down to <=1.6 m with no gap >3 s in line of sight. Range at which the cumulated number of returns first reaches 1/2/3."""
import numpy as np
W={}                                                                      # per-1 s-window P(no return) by range, for the 'independent windows' prediction
b=np.array([1.0,1.5,2.0,2.5,3.0,3.5,4.0])
def split(x,gap=30): return np.split(x,np.flatnonzero(np.diff(x[:,1])>gap)+1)
for name in ('rope','control'):
    r=np.load(f'p3_robust_{name}.npy'); first={1:[],2:[],3:[]}; sp=[]; ids=[]; nohit={k:[] for k in b}
    # window table
    tab=[]
    for v in np.unique(r[:,0]):
        for s in split(r[r[:,0]==v][np.argsort(r[r[:,0]==v][:,1])]):
            w=((s[:,1]-s[0,1])//10).astype(int)
            for k in np.unique(w): y=s[w==k]; tab.append((y[:,2].mean(),y[:,3].sum()==0))
    tab=np.array(tab,float); pw=[tab[(tab[:,0]>=lo)&(tab[:,0]<lo+0.5),1].mean() for lo in b[:-1]]
    pred=[]
    for v in np.unique(r[:,0]):
        for s in split(r[r[:,0]==v][np.argsort(r[r[:,0]==v][:,1])]):
            j=int(np.argmin(s[:,2]))
            if s[j,2]>1.6: continue
            far=np.flatnonzero(s[:j+1,2]>=3.4)
            if len(far)==0: continue
            a=s[far[-1]:j+1]; c=np.cumsum(a[:,3]); T=(a[-1,1]-a[0,1])*0.1; sp.append((a[0,2]-a[-1,2])/max(T,0.1)); ids.append(v)
            for k in first: f=np.flatnonzero(c>=k); first[k].append(a[f[0],2] if len(f) else 0.0)
            pr={}
            for R in (2.5,2.0,1.5):
                q=a[a[:,2]>=R]; w=((q[:,1]-a[0,1])//10).astype(int) if len(q) else np.array([]); p=1.0
                for u in np.unique(w): y=q[w==u]; frac=min(1.0,len(y)/10); p*=np.interp(y[:,2].mean(),b[:-1]+0.25,pw)**frac
                pr[R]=p
            pred.append([pr[R] for R in (2.5,2.0,1.5)])
    pred=np.array(pred); n=len(sp); print(f'== {name}: approaches {n} (distinct points {len(set(ids))}), closing speed m/s 25/50/75%: {np.percentile(sp,[25,50,75]).round(2)}')
    for k in first: x=np.array(first[k]); print(f'   range when cumulated returns reach {k}: 10/25/50/75/90% = {np.percentile(x,[10,25,50,75,90]).round(2)} m')
    for q,R in enumerate((2.5,2.0,1.5)): x1=np.array(first[1]); x3=np.array(first[3]); print(f'   not yet returned once by {R} m: observed {(x1<R).mean():.2f}, independent-window prediction {pred[:,q].mean():.3f};  fewer than 3 returns by {R} m: observed {(x3<R).mean():.2f}')
