import sys; sys.path.insert(0,'/home/user/work/lio_dev')
import numpy as np
from realtime.benchmarks import degeneracy as D
from realtime.config import g1
np.set_printoptions(precision=2,suppress=True,linewidth=220)
run=D.walk(D.corridor(sys.argv[1]),5.0,seed=int(sys.argv[2]))
# geometry of the scans at the times in question: which surfaces are within reach, and how the ranges are distributed
for k,(scan,T) in enumerate(zip(run.scans,run.truth)):
    if k%6: continue
    xyz=scan.xyz; r=np.linalg.norm(xyz,axis=1); w=xyz@T[:3,:3].T+T[:3,3]
    fl=np.abs(w[:,2]-np.percentile(w[:,2],2))<0.1
    print(f"{scan.t_end:.1f} pos {T[:3,3]} n {len(r)} range p50 {np.median(r):.1f} p99 {np.percentile(r,99):.1f} z {np.percentile(w[:,2],[1,50,99])} low {fl.mean():.2f} up {(w[:,2]>1.0).mean():.2f} x {np.percentile(w[:,0],[0,1,99,100])} y {np.percentile(w[:,1],[0,1,99,100])}")
