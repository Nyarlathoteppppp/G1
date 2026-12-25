import sys,torch,numpy as np
from realtime.vision.lingbot_local import *
W="/home/user/work/lingbot_local/weights"; S="/home/user/robbyant/lingbot-navi"
be=TorchBackend(W,S,sys.argv[1],1)
x=patches(np.random.default_rng(0).integers(0,255,(480,640,3),np.uint8)); be.encode(x)
from torch.profiler import profile
with profile() as p: be.encode(x)
print(p.key_averages().table(sort_by="self_cpu_time_total",row_limit=9,max_name_column_width=50))
