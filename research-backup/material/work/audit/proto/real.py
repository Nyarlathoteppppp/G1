"""H/B statistics and accuracy of the prototype on REAL GrandTour data (ANYmal, MID-360). kappa=0 equals the committed estimator."""
import sys; sys.path.insert(0,'/home/user/G1'); W='/home/user/work/audit/proto'
import importlib.util, numpy as np, realtime
sp=importlib.util.spec_from_file_location('realtime._core',W+'/out/_core.cpython-312-x86_64-linux-gnu.so'); m=importlib.util.module_from_spec(sp); sys.modules['realtime._core']=m; sp.loader.exec_module(m); realtime._core=m
from realtime.benchmarks.lio_grandtour import *; from realtime.benchmarks.trajectory import prism_error
_core=m; assert 'proto' in _core.__file__
for ms in sys.argv[1:]:
    M=GrandTourMission('/home/user/data/grandtour/'+ms)
    for kappa in (0.,3.):
        c=_core.LioConfig(); c.T_imu_lidar=M.T_imu_lidar; c.degeneracy_kappa=kappa; L=_core.Lio(c); imu=M.imu(); k=0; t=[];T=[];Q=[]
        for s in M.scans(0,None):
            j=np.searchsorted(imu[:,0],s.t_end+.006); L.add_imu_batch(imu[k:j]); k=j; r=L.process(s.t0,s.t_end,s.xyz,s.rel_time)
            if r.just_levelled: t.clear(),T.clear(),Q.clear()
            if not r.ok: continue
            t.append(r.t),T.append(r.T_world_imu); Q.append([r.hb[0],max(r.localizability),r.gated,r.true_info[0],r.ms_match,r.ms_total])
        Q=np.array(Q); e=prism_error(np.array(t),np.array(T),*M.prism())
        print(f'{ms} kappa {kappa:.0f}: ATE {100*e["ate_rmse"]:.2f} cm max {100*e["ate_max"]:.1f}; H/B min/p1/p5/p50 {Q[:,0].min():.1f}/{np.percentile(Q[:,0],1):.1f}/{np.percentile(Q[:,0],5):.1f}/{np.median(Q[:,0]):.1f}; share H/B<3 {np.mean(Q[:,0]<3):.4f} <5 {np.mean(Q[:,0]<5):.4f} <10 {np.mean(Q[:,0]<10):.4f}; loc worst p50/p99/max {1e3*np.median(Q[:,1]):.1f}/{1e3*np.percentile(Q[:,1],99):.1f}/{1e3*Q[:,1].max():.1f} mm; gated scans {np.mean(Q[:,2]>0):.4f}; ms match/total p50 {np.median(Q[:,4]):.2f}/{np.median(Q[:,5]):.2f}',flush=True)
