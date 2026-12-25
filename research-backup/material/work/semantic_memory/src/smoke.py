"""Smoke test on the published sample memory: first block only, incremental decoder vs published full recomputation."""
import os, sys, time, json, resource
import numpy as np, torch
torch.set_num_threads(int(os.environ.get("T","3")))
from realtime.vision.lingbot_global import LingBotGlobal
from realtime.semantic_memory.memory import ModelInput
t=time.perf_counter()
g=LingBotGlobal("/home/user/work/semantic_memory/ckpt","/home/user/robbyant/lingbot-navi",int8=os.environ.get("I8")=="1")
print("load s",round(time.perf_counter()-t,1),flush=True)
d=np.load("/home/user/robbyant/lingbot-navi/examples/sample_data/memory.npz")
b=d["block_cu_seqlens"]; n=int(b[1]) if len(sys.argv)<2 else int(b[int(sys.argv[1])])
k=1 if len(sys.argv)<2 else int(sys.argv[1])
m=ModelInput(d["memory_xyz"][:n].copy(),d["memory_features"][:n].copy(),b[:k+1].copy(),np.eye(4),np.arange(n),1,0.0)
print("points",n,"encode s",round(g.encode(m),1),"load",os.getloadavg(),flush=True)
for q in ["a chair","an elephant"]:
    a=g.ground(q, max_tokens=40, max_objects=3); print(q,"|",a.text,"|",a.finish_reason,a.centers.round(2).tolist(),{k:round(v,2) for k,v in a.timing.items()},flush=True)
print("peak RSS GB",resource.getrusage(resource.RUSAGE_SELF).ru_maxrss/1e6)
