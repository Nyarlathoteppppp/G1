import sys,time,torch,numpy as np
n=int(sys.argv[1]); p=sys.argv[2]
from realtime.vision.lingbot_local import *
W="/home/user/work/lingbot_local/weights"; S="/home/user/robbyant/lingbot-navi"
be=TorchBackend(W,S,p,n)
x=patches(np.random.default_rng(0).integers(0,255,(480,640,3),np.uint8))
for i in range(4):
    a=time.perf_counter();c=time.process_time();f=be.encode(x);b=time.perf_counter();print(p,n,"wall %.0f cpu %.0f"%((b-a)*1e3,(time.process_time()-c)*1e3),flush=True)
