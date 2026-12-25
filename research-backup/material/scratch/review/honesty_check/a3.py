"""Schedule of the oracle, counted with the real tick code; the simulator calls tick every `period`."""
import numpy as np, json, collections
from types import SimpleNamespace as NS
import realtime.vision.lingbot_local as L
from realtime.simulation.closed_loop import Latency
L._route_odom=lambda sim: np.column_stack([np.arange(0,50,.5),np.zeros(100)])
for delay in (0.2,0.7,1.2):
    lat=Latency(); print("model latency field", {k:v for k,v in vars(lat).items() if "model" in k}) if delay==0.2 else None
    lat.model=(delay,0.05*delay)
    ev=[]; sim=NS(robot=NS(t=0.0),rng=np.random.default_rng(0),run_cfg=NS(latency=lat),fault=lambda n:False)
    sim.core=NS(body_pose=lambda t:(np.eye(4),None),nav=NS(goal=NS(id=1),path=None),prediction=None); sim.at=lambda t,f,*a: ev.append((t,f,a))
    p=L.OraclePredictor(L.OracleConfig(noise=0.1)); got=[]
    for i in range(30000):
        t=sim.robot.t=round(i*0.01,2)
        for e in [e for e in ev if e[0]<=t]:
            ev.remove(e); e[1](*e[2]); got.append((t,e[2][1]))
        if i%20==0: p.tick(sim)
    got=np.array(got); per=np.diff(got[:,0]); age=np.concatenate([np.arange(a,b,0.1)-s for (a,s),(b,_) in zip(got[:-1],got[1:])])
    print("delay",delay,"answers",len(got),"interval between answers median",np.median(per).round(2),"p5/p95",np.percentile(per,[5,95]).round(2),"mean",per.mean().round(2),"age median/max",np.median(age).round(2),age.max().round(2))
S="/tmp/claude-0/s/952302915169/scratchpad/md/"
W=collections.Counter()
for f in ("eval_crossing.jsonl","eval_crossing3.jsonl"):
    for x in open(S+f):
        r=json.loads(x)
        for c in r["collisions"][:1]: W[(f,r["usage"],str(c.get("what",c.get("with",c.get("label","?")))))]+=1
for k,v in sorted(W.items()): print(k,v)
r=json.loads(open(S+"eval_crossing.jsonl").readline()); print(sorted(r))
