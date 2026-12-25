import json,sys
from realtime.simulation.closed_loop import *; from realtime.simulation.world import SCENES
from realtime.vision.lingbot_local import *
for name,c in (("none",None),("observation",OracleConfig(period=0.2)),("delivery",OracleConfig(period=0.2,anchor="delivery"))):
    for lat in ((0.7,),) if c is None else ((0.7,),(1.2,)):
        run=RunConfig(0,60.0,latency=Latency(model=(lat[0],0.03))); p=None if c is None else OraclePredictor(c)
        s=ClosedLoop(SCENES["office"](),run,predictor=p); used=[]
        orig=s.core.front.nav.step
        def step(*a,_o=orig,**k):
            r=_o(*a,**k)
            if r.prior is not None: used.append((r.prior.reason,r.prior.weight))
            return r
        s.core.front.nav.step=step
        r=s.run(); from collections import Counter
        print(name,lat[0],{k:r[k] for k in ("success","time_s","path_m","min_clearance_m","collisions")},"sent",p and p.sent,dict(Counter(u[0] for u in used)),"mean weight",round(float(np.mean([u[1] for u in used])),3) if used else None,flush=True)
