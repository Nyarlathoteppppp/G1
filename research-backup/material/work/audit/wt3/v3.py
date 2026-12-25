"""Newest working tree (snapshot 16:34 UTC), SYNTHETIC, 3 seeds: error, when the filter sigma latches, honesty after re-observing structure; coarse map levels."""
import sys; sys.path.insert(0,'/home/user/work/audit/wt3'); from wt_gate import *
def first(b,n):
    c=0
    for i,x in enumerate(b):
        c=c+1 if x else 0
        if c>=n: return i
    return -1
def drift(sg,w=300): return np.array([np.sqrt(max(0,(sg[max(0,i-w):i+1]**2).max()-(sg[max(0,i-w):i+1]**2).min())) for i in range(len(sg))])
J=[(n,rm,leg,3,None) for n,rm in (('syn_corr',12.),('syn_corr',19.),('syn_floor',40.)) for leg in (None,1.02)]+[('syn_corrdoor',19.,leg,lv,None) for lv in (3,1) for leg in (None,1.02)]+[('syn_corrdoor',19.,None,1,0.),('syn_office20',40.,None,3,None)]
for n,rm,leg,lv,rat in J:
    o=[]
    for s in range(3 if n!='syn_office20' else 1):
        r=run(n,rm,leg=leg,seed=s,levels=lv,**({} if rat is None else dict(degeneracy_ratio=rat))); e,sg=r['e'],r['q'][:,1]; i=first(sg>.8,11); bad=(sg<=.1)&(e>.3)
        o.append(f'max {e.max():.2f} end {e[-1]:.2f} sigma_end {sg[-1]:.2f} latch '+(f'at err {e[i]:.2f}' if i>=0 else 'never')+f', silent(sg<.1,e>.3) {bad.mean():.0%} up to {e[bad].max() if bad.any() else 0:.2f}')
    print(f'{n} {rm:.0f} m legs={leg is not None} levels={lv} ratio={rat}: ATE0 {100*r["ate"]:.2f} |',' || '.join(o),flush=True)
