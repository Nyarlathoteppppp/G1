"""(1) first single-scan crossing of each check, (2) map-level ablation for the doorway corridor, (3) open hall: floor only. SYNTHETIC."""
import sys; sys.path[:0]=['/home/user/work/audit/proto','/tmp/claude-0/s/952302915169/scratchpad/audit-lidar/sim']
import gate as G; from gate import *
import pathlib
_core=G._core
base=_core.LioConfig
for nm,f in (('levels 3 (default)',lambda c:None),('levels 1',lambda c:setm(c,levels=1)),('levels 2',lambda c:setm(c,levels=2)),('min_points 20',lambda c:setm(c,min_points=20)),('information_scale 0.05',lambda c:setattr(c,'information_scale',.05)),('huber 1.0',lambda c:setattr(c,'huber',1.0))):
    def setm(c,**k):
        m=c.map
        for a,b in k.items(): setattr(m,a,b)
        c.map=m
    def mk(f=f): c=base(); f(c); return c
    class P: pass
    P.LioConfig=staticmethod(mk); P.Lio=_core.Lio; G._core=P
    for n,rm in (('syn_corrdoor',19.),('syn_corr',19.),('syn_office20',40.)):
        r=G.run(n,rm); print(f'{nm:24s} {n:13s} rmax {rm:.0f}: max|x err| {np.abs(r["fx"][:,0]).max():.3f} m ATE {100*r["ate"]:.2f} cm',flush=True)
