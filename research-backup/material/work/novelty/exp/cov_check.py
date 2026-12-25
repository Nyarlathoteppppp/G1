"""PUBLIC REAL data (GrandTour, ANYmal, inverted MID-360; NOT G1). Is the covariance reported by our LIO usable as an error bound?
Compares the reported position sigma with the error against the total station (constant offset removed by the alignment)."""
import sys, numpy as np
sys.path.insert(0,'/home/user/G1')
from realtime import _core
from realtime.benchmarks.lio_grandtour import make_config
from realtime.benchmarks.trajectory import prism_error
from realtime.sensors.grandtour import GrandTourMission
for m in sys.argv[1:]:
    g=GrandTourMission('/home/user/data/grandtour/'+m); cfg=make_config(g,[]); lio=_core.Lio(cfg); imu=g.imu(); k=0; t=[];T=[];S=[]
    for scan in g.scans(0,None):
        j=np.searchsorted(imu[:,0],scan.t_end+cfg.lidar_time_offset+0.006); lio.add_imu_batch(imu[k:j]); k=j
        r=lio.process(scan.t0,scan.t_end,scan.xyz,scan.rel_time)
        if r.just_levelled: t.clear();T.clear();S.clear()
        if r.ok: t.append(r.t);T.append(r.T_world_imu);S.append(np.asarray(r.pose_cov))
    t=np.array(t);T=np.array(T);S=np.array(S); tq,p=g.prism(); e=prism_error(t,T,tq,p); err=np.linalg.norm(e['_est']-e['_gt'],axis=1)
    sg=np.sqrt(np.einsum('nii->n',S[:,3:6,3:6])); s=np.interp(e['_t'],t,sg)
    d2=err**2/s**2
    out=[f'{m}: scans {len(t)} ATE {1e2*e["ate_rmse"]:.2f} cm | reported 3-D sigma p50 {1e3*np.median(s):.2f} mm | err/sigma p50 {np.median(err/s):.1f} p95 {np.percentile(err/s,95):.1f} | share within 2.8 sigma-ish(trace) {np.mean(err<2.8*s/np.sqrt(3)):.3f}']
    # local increments: 2 s displacement error vs sqrt(2) sigma
    for tau in (1,2,5):
        i=np.arange(len(e['_t'])); j=np.searchsorted(e['_t'],e['_t']+tau); ok=(j<len(i)); i=i[ok]; j=j[ok]; ok=np.abs(e['_t'][j]-e['_t'][i]-tau)<0.1; i=i[ok]; j=j[ok]
        de=np.linalg.norm((e['_est'][j]-e['_est'][i])-(e['_gt'][j]-e['_gt'][i]),axis=1); mv=np.linalg.norm(e['_gt'][j]-e['_gt'][i],axis=1)>0.2*tau; b=np.sqrt(s[i]**2+s[j]**2)
        out.append(f'  tau {tau}s n={mv.sum()} increment error p95 {1e3*np.percentile(de[mv],95):.0f} mm, median reported sqrt(s_i^2+s_j^2) {1e3*np.median(b[mv]):.1f} mm, inflation for 95% (err/reported p95) {np.percentile((de/b)[mv],95):.1f}')
    print('\n'.join(out),flush=True)
