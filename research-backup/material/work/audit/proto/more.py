"""(1) first single-scan crossing of each check, (2) map-level ablation for the doorway corridor, (3) open hall: floor only. SYNTHETIC."""
import sys; sys.path[:0]=['/home/user/work/audit/proto','/tmp/claude-0/s/952302915169/scratchpad/audit-lidar/sim']
import gate as G; from gate import *
import pathlib
for n,rmax in (('syn_corr',12.),('syn_corr',19.),('syn_corr',25.),('syn_corr',30.)):
    r=run(n,rmax); q=r['q']; ex=np.linalg.norm(r['fx'],axis=1); s=f'{n} rmax {rmax:.0f} max err {ex.max():.2f} m; first scan with'
    for nm,m in (('loc>0.10',q[:,1]>.1),('H/B<10',q[:,2]<10),('H/B<3',q[:,2]<3)): s+=f' {nm}: '+('never;' if not m.any() else f'err {ex[np.argmax(m)]:.2f} m;')
    print(s,'min H/B',round(q[:,2].min(),2),flush=True)
D=pathlib.Path('/tmp/claude-0/s/952302915169/scratchpad/audit-lidar/data')
if not (D/'syn_floor'/'gt.npz').exists():
    from gen import Traj,make; import scenes
    z=np.load(D.parent/'g1'/'corridor.npz'); make(D/'syn_floor',Traj(z['t'],z['R'],z['p'],6.0),np.array([scenes.box(-100,150,-100,100,-.5,0)]),sig_r=.02,sig_a=.1)
for nm,kw in (('committed',{}),('gate k=3',dict(kappa=3.)),('leg only',dict(leg=1.02)),('gate k=3 + leg',dict(kappa=3.,leg=1.02))):
    r=run('syn_floor',40.,**kw); q=r['q']; ex=np.linalg.norm(r['fx'],axis=1); i=np.argmax(q[:,2]<3); j=np.argmax(q[:,1]>.1); print(f'syn_floor (open hall, floor only) {nm:15s} max err {ex.max():.2f} m, |x| {np.abs(r["fx"][:,0]).max():.2f}, |y| {np.abs(r["fx"][:,1]).max():.2f}; match min {q[:,0].min():.2f}; loc p50/max {1e3*np.median(q[:,1]):.0f}/{1e3*q[:,1].max():.0f} mm; share loc>0.1 {np.mean(q[:,1]>.1):.2f}, H/B<3 {np.mean(q[:,2]<3):.2f}; H/B p50 {np.median(q[:,2]):.2f}; gated dirs {q[:,3].mean():.2f}',flush=True)
base=_core.LioConfig
for nm,f in (('levels 3 (default)',lambda c:None),('levels 1',lambda c:setm(c,levels=1)),('levels 2',lambda c:setm(c,levels=2)),('min_points 20',lambda c:setm(c,min_points=20)),('information_scale 0.05',lambda c:setattr(c,'information_scale',.05))):
    def setm(c,**k):
        m=c.map
        for a,b in k.items(): setattr(m,a,b)
        c.map=m
    def mk(f=f): c=base(); f(c); return c
    class P: pass
    P.LioConfig=staticmethod(mk); P.Lio=_core.Lio; G._core=P
    for n,rm in (('syn_corrdoor',19.),('syn_corr',19.),('syn_office20',40.)):
        r=G.run(n,rm); print(f'{nm:24s} {n:13s} rmax {rm:.0f}: max|x err| {np.abs(r["fx"][:,0]).max():.3f} m ATE {100*r["ate"]:.2f} cm',flush=True)
