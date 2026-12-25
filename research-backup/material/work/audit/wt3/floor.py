import sys; sys.path.insert(0,'/home/user/work/audit/wt3'); import wt_gate as W; from wt_gate import *
_core=W._core; orig=_core.Lio
for leg in (None,1.02):
    for kw in ({},dict(max_correction=1e9,max_weak_correction=1e9),dict(degeneracy_ratio=0.)):
        rec=[]
        class L2:
            def __init__(s,c): s.l=orig(c)
            def __getattr__(s,n): return getattr(s.l,n)
            def process(s,*a):
                r=s.l.process(*a); rec.append((r.ok,r.levelled,r.rejected,r.position_sigma,r.ignored_directions,r.weak_directions,r.matched/max(1,r.points_match),np.linalg.norm(r.velocity))); return r
        class C: LioConfig=_core.LioConfig; Lio=L2
        W._core=C; r=W.run('syn_floor',40.,leg=leg,seed=0,**kw); a=np.array(rec,float); e=r['e']
        print(f'floor legs={leg} {kw}: ok {a[:,0].mean():.2f} rejected {a[:,2].mean():.2f} max err(ok frames) {e.max():.2f}')
        for i in range(60,len(a),130): print('   t=%5.1f ok %d rej %d sigma %.3g ignored %d weak %d match %.2f |v| %.2f'%(i/10,a[i,0],a[i,2],a[i,3],a[i,4],a[i,5],a[i,6],a[i,7]))
