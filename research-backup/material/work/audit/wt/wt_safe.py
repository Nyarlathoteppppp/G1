"""When would the working-tree supervisor rule (position_sigma>0.6 m for 1 s = latch, >0.1 m = slow) react, and what is the error after sigma has recovered? SYNTHETIC."""
import sys; sys.path.insert(0,'/home/user/work/audit/wt'); from wt_gate import *
def first(b,n):
    c=0
    for i,x in enumerate(b):
        c=c+1 if x else 0
        if c>=n: return i
    return -1
for n,rm in (('syn_corr',12.),('syn_corr',19.),('syn_corr',25.),('syn_floor',40.)):
    for nm,leg in (('no legs',None),('legs',1.02)):
        o=[]
        for s in range(3):
            r=run(n,rm,leg=leg,seed=s); e,sg,ig=r['e'],r['q'][:,1],r['q'][:,3]; i=first(sg>.6,11); d=first(sg>.1,1); b=np.flatnonzero((sg[:-1]>.1)&(sg[1:]<=.1)); bad=(sg<=.1)&(e>.3)
            o.append(f'latch '+(f'at err {e[i]:.2f}' if i>=0 else 'never')+f', slow from err {e[d]:.2f}, sigma<=0.1 while err>0.3: {bad.mean():.0%} of scans, worst err then {e[bad].max() if bad.any() else 0:.1f}, max err {e.max():.1f}')
        print(n,rm,nm,'|',' || '.join(o),flush=True)
for lv in (3,1):
    for rat in (20.,0.):
        for leg in (None,1.02):
            R=[run('syn_corrdoor',19.,leg=leg,seed=s,levels=lv,degeneracy_ratio=rat) for s in range(3)]
            print(f'syn_corrdoor 19 levels {lv} ratio {rat:.0f} legs {leg is not None}: max err {np.array([r["e"].max() for r in R])}',flush=True)
R=[run('syn_corr',12.,leg=1.02,seed=s,degeneracy_ratio=0.) for s in range(3)]; print('syn_corr 12 ratio 0 legs True: max err',np.array([r["e"].max() for r in R]),flush=True)
R=[run('syn_corr',19.,leg=1.02,seed=s,degeneracy_ratio=0.) for s in range(3)]; print('syn_corr 19 ratio 0 legs True: max err',np.array([r["e"].max() for r in R]),flush=True)
