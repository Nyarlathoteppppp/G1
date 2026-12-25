"""REAL public data (GrandTour, quadruped, NOT a G1). Error of the pose increment used to re-anchor a stale prediction, project LIO (MID-360) vs Leica prism. Regenerated trajectories lio2_*.npz."""
import numpy as np
S='/tmp/claude-0/s/952302915169/scratchpad/novelty-search/exp/'
for m in ('HAUS-1','ETH-2','ICE-1','CON-2','ARC-6','HEAP-1'):
    z=np.load(S+f'lio2_{m}.npz'); t,e,g=z['prism_t'],z['prism_est'],z['prism_gt']; r=[]
    for tau in (1,2,5,10):
        j=np.searchsorted(t,t+tau); i=np.nonzero(j<len(t))[0]; k=j[i]; o=np.abs(t[k]-t[i]-tau)<0.1; i,k=i[o],k[o]; d=np.linalg.norm((e[k]-e[i])-(g[k]-g[i]),axis=1); mv=np.linalg.norm(g[k]-g[i],axis=1)>0.2*tau
        r.append(f'{tau}s: n={mv.sum()} p50/p95/p99 = {1e3*np.median(d[mv]):.0f}/{1e3*np.percentile(d[mv],95):.0f}/{1e3*np.percentile(d[mv],99):.0f} mm' if mv.sum()>50 else f'{tau}s: n={mv.sum()}')
    print(m,' | '.join(r))
