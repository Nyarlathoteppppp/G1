"""Held-out places for relocalisation: same generator as the benchmark, other seeds."""
import sys, time, numpy as np
from pathlib import Path
from realtime.benchmarks import relocalisation as R
from realtime.benchmarks.closed_loop_batch import start_poses
from realtime.config import g1
from realtime.geometry import make, rot
work=Path(sys.argv[1]); seed=int(sys.argv[2]); offset=int(sys.argv[3]); n=int(sys.argv[4])
rng=np.random.default_rng(seed+1000)
T=[make(rot("z",yaw)@rot("y",rng.normal(0,0.03))@rot("x",rng.normal(0,0.03)),[x,y,0.79])@g1.T_BODY_IMU for x,y,yaw in start_poses("office",n,seed=seed,clearance=0.45)]
t0=time.time()
for name in R.SETS:
    clouds=[R._scan((offset+i,t,name!="places")) for i,t in enumerate(T)]
    np.savez_compressed(work/f"{name}.npz",T=np.array(T),n=[len(c) for c in clouds],cloud=np.concatenate(clouds))
    print(name,len(clouds),round(time.time()-t0,1),flush=True)
