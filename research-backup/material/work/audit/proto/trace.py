"""When would each health check fire? Committed estimator (gate off), SYNTHETIC featureless corridor, ranges cut to rmax."""
import sys; sys.path[:0]=['/home/user/work/audit/proto']
from gate import *
def first(m,n=10):
    c=0
    for i,v in enumerate(m):
        c=c+1 if v else 0
        if c>=n: return i
    return None
for n in ('syn_corr','syn_corrdoor','syn_office20'):
    for rmax in (12.,19.,40.):
        r=run(n,rmax); q=r['q']; ex=np.linalg.norm(r['fx'],axis=1)
        print(f'== {n} rmax {rmax:.0f}: max err {ex.max():.2f} m'); s=''
        for nm,m in (('match<0.35',q[:,0]<.35),('localizability>0.10 m',q[:,1]>.10),('H/B<3',q[:,2]<3),('H/B<5',q[:,2]<5),('1/sqrt(eig(H-B))>0.10',np.maximum(q[:,7],1e-6)<100)):
            i=first(m); s+=f'  {nm}: '+('never' if i is None else f'1 s sustained at x_true={r["x"][i]:.1f} m, error then {ex[i]:.2f} m')+f' (share {m.mean():.2f})\n'
        print(s,flush=True)
        if n=='syn_corr' and rmax<40: k=np.arange(20,len(ex),45); print('  x_true',r['x'][k]); print('  err x ',r['fx'][k,0]); print('  loc mm',1e3*q[k,1]); print('  H/B   ',q[k,2],flush=True)
